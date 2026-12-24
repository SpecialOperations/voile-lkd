/* obelisk_csc.c: Minimal DirectShow Color Space Converter filter (CLSID_Colour).
 *
 * Implements {1643E180-90F5-11CE-97D5-00AA0055595A} for RGB24 <-> RGB32/ARGB32
 * conversion so Unity 6 WebCamTexture (which requests MEDIASUBTYPE_RGB32 on
 * SampleGrabber) connects cleanly to Wine's V4L2 qcap.so (which outputs RGB24).
 */
#define COBJMACROS
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <dshow.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static LONG g_dll_refs = 0;

static const GUID *const g_subtypes[3] = {
    &MEDIASUBTYPE_RGB32,
    &MEDIASUBTYPE_ARGB32,
    &MEDIASUBTYPE_RGB24,
};

static int subtype_bpp(const GUID *sub)
{
    if (IsEqualGUID(sub, &MEDIASUBTYPE_RGB24)) return 24;
    if (IsEqualGUID(sub, &MEDIASUBTYPE_RGB32) || IsEqualGUID(sub, &MEDIASUBTYPE_ARGB32)) return 32;
    return 0;
}

static void free_mt(AM_MEDIA_TYPE *mt)
{
    if (!mt) return;
    if (mt->cbFormat && mt->pbFormat) {
        CoTaskMemFree(mt->pbFormat);
        mt->pbFormat = NULL;
        mt->cbFormat = 0;
    }
    if (mt->pUnk) {
        IUnknown_Release(mt->pUnk);
        mt->pUnk = NULL;
    }
}

static HRESULT copy_mt(AM_MEDIA_TYPE *dst, const AM_MEDIA_TYPE *src)
{
    *dst = *src;
    dst->pbFormat = NULL;
    dst->pUnk = NULL;
    if (src->cbFormat && src->pbFormat) {
        dst->pbFormat = CoTaskMemAlloc(src->cbFormat);
        if (!dst->pbFormat) {
            dst->cbFormat = 0;
            return E_OUTOFMEMORY;
        }
        memcpy(dst->pbFormat, src->pbFormat, src->cbFormat);
    }
    if (src->pUnk) {
        IUnknown_AddRef(src->pUnk);
        dst->pUnk = src->pUnk;
    }
    return S_OK;
}

static HRESULT make_video_mt(AM_MEDIA_TYPE *dst, const AM_MEDIA_TYPE *ref_in, const GUID *out_sub)
{
    int bpp = subtype_bpp(out_sub);
    if (!bpp || !ref_in->pbFormat || ref_in->cbFormat < sizeof(VIDEOINFOHEADER))
        return E_INVALIDARG;

    const VIDEOINFOHEADER *in_vih = (const VIDEOINFOHEADER *)ref_in->pbFormat;
    LONG w = in_vih->bmiHeader.biWidth;
    LONG h = in_vih->bmiHeader.biHeight;
    LONG ah = h < 0 ? -h : h;
    if (w <= 0 || ah <= 0) return E_INVALIDARG;

    DWORD stride = ((DWORD)w * (DWORD)(bpp / 8) + 3u) & ~3u;
    DWORD img_size = stride * (DWORD)ah;

    memset(dst, 0, sizeof *dst);
    dst->majortype = MEDIATYPE_Video;
    dst->subtype = *out_sub;
    dst->bFixedSizeSamples = TRUE;
    dst->bTemporalCompression = FALSE;
    dst->lSampleSize = img_size;
    dst->formattype = FORMAT_VideoInfo;
    dst->cbFormat = sizeof(VIDEOINFOHEADER);
    dst->pbFormat = CoTaskMemAlloc(sizeof(VIDEOINFOHEADER));
    if (!dst->pbFormat) return E_OUTOFMEMORY;

    VIDEOINFOHEADER *vih = (VIDEOINFOHEADER *)dst->pbFormat;
    memset(vih, 0, sizeof *vih);
    vih->rcSource = in_vih->rcSource;
    vih->rcTarget = in_vih->rcTarget;
    vih->AvgTimePerFrame = in_vih->AvgTimePerFrame;
    vih->dwBitRate = in_vih->dwBitRate;
    vih->bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    vih->bmiHeader.biWidth = w;
    vih->bmiHeader.biHeight = h;
    vih->bmiHeader.biPlanes = 1;
    vih->bmiHeader.biBitCount = (WORD)bpp;
    vih->bmiHeader.biCompression = BI_RGB;
    vih->bmiHeader.biSizeImage = img_size;
    return S_OK;
}

static BOOL is_valid_input_mt(const AM_MEDIA_TYPE *pmt)
{
    if (!pmt) return FALSE;
    if (!IsEqualGUID(&pmt->majortype, &MEDIATYPE_Video)) return FALSE;
    if (!subtype_bpp(&pmt->subtype)) return FALSE;
    if (!IsEqualGUID(&pmt->formattype, &FORMAT_VideoInfo)) return FALSE;
    if (!pmt->pbFormat || pmt->cbFormat < sizeof(VIDEOINFOHEADER)) return FALSE;
    const VIDEOINFOHEADER *vih = (const VIDEOINFOHEADER *)pmt->pbFormat;
    if (vih->bmiHeader.biWidth <= 0 || vih->bmiHeader.biHeight == 0) return FALSE;
    if (vih->bmiHeader.biCompression != BI_RGB) return FALSE;
    return TRUE;
}

/* ---- Forward declarations --------------------------------------------------------------------- */

typedef struct CscFilter CscFilter;

typedef struct CscInputPin {
    IPin IPin_iface;
    IMemInputPin IMemInputPin_iface;
    CscFilter *filter;
    IPin *peer;
    IMemAllocator *alloc;
    AM_MEDIA_TYPE mt;
    BOOL has_mt;
    BOOL flushing;
} CscInputPin;

typedef struct CscOutputPin {
    IPin IPin_iface;
    CscFilter *filter;
    IPin *peer;
    IMemInputPin *peer_mem;
    IMemAllocator *alloc;
    AM_MEDIA_TYPE mt;
    BOOL has_mt;
} CscOutputPin;

struct CscFilter {
    IBaseFilter IBaseFilter_iface;
    LONG ref;
    CRITICAL_SECTION cs;
    FILTER_STATE state;
    IFilterGraph *graph; /* weak reference per DirectShow spec */
    IReferenceClock *clock;
    WCHAR name[MAX_FILTER_NAME];
    CscInputPin in_pin;
    CscOutputPin out_pin;
};

static inline CscFilter *filter_from_IBaseFilter(IBaseFilter *iface)
{
    return (CscFilter *)iface;
}
static inline CscInputPin *inpin_from_IPin(IPin *iface)
{
    return (CscInputPin *)((char *)iface - offsetof(CscInputPin, IPin_iface));
}
static inline CscInputPin *inpin_from_IMemInputPin(IMemInputPin *iface)
{
    return (CscInputPin *)((char *)iface - offsetof(CscInputPin, IMemInputPin_iface));
}
static inline CscOutputPin *outpin_from_IPin(IPin *iface)
{
    return (CscOutputPin *)((char *)iface - offsetof(CscOutputPin, IPin_iface));
}

/* ---- IEnumMediaTypes -------------------------------------------------------------------------- */

typedef struct CscEnumMT {
    IEnumMediaTypes iface;
    LONG ref;
    ULONG idx;
    ULONG count;
    AM_MEDIA_TYPE types[3];
} CscEnumMT;

static HRESULT STDMETHODCALLTYPE enum_mt_qi(IEnumMediaTypes *iface, REFIID riid, void **ppv)
{
    if (!ppv) return E_POINTER;
    if (IsEqualIID(riid, &IID_IUnknown) || IsEqualIID(riid, &IID_IEnumMediaTypes)) {
        *ppv = iface;
        IEnumMediaTypes_AddRef(iface);
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE enum_mt_addref(IEnumMediaTypes *iface)
{
    CscEnumMT *e = (CscEnumMT *)iface;
    return (ULONG)InterlockedIncrement(&e->ref);
}

static ULONG STDMETHODCALLTYPE enum_mt_release(IEnumMediaTypes *iface)
{
    CscEnumMT *e = (CscEnumMT *)iface;
    ULONG r = (ULONG)InterlockedDecrement(&e->ref);
    if (r == 0) {
        for (ULONG i = 0; i < e->count; i++) free_mt(&e->types[i]);
        free(e);
        InterlockedDecrement(&g_dll_refs);
    }
    return r;
}

static HRESULT STDMETHODCALLTYPE enum_mt_next(IEnumMediaTypes *iface, ULONG c, AM_MEDIA_TYPE **out, ULONG *fetched)
{
    CscEnumMT *e = (CscEnumMT *)iface;
    if (!out) return E_POINTER;
    if (c > 1 && !fetched) return E_POINTER;
    ULONG got = 0;
    while (got < c && e->idx < e->count) {
        AM_MEDIA_TYPE *copy = CoTaskMemAlloc(sizeof(AM_MEDIA_TYPE));
        if (!copy) return E_OUTOFMEMORY;
        HRESULT hr = copy_mt(copy, &e->types[e->idx]);
        if (FAILED(hr)) { CoTaskMemFree(copy); return hr; }
        out[got++] = copy;
        e->idx++;
    }
    if (fetched) *fetched = got;
    return got == c ? S_OK : S_FALSE;
}

static HRESULT STDMETHODCALLTYPE enum_mt_skip(IEnumMediaTypes *iface, ULONG c)
{
    CscEnumMT *e = (CscEnumMT *)iface;
    if (e->idx + c <= e->count) { e->idx += c; return S_OK; }
    e->idx = e->count;
    return S_FALSE;
}

static HRESULT STDMETHODCALLTYPE enum_mt_reset(IEnumMediaTypes *iface)
{
    ((CscEnumMT *)iface)->idx = 0;
    return S_OK;
}

static IEnumMediaTypesVtbl g_enum_mt_vtbl;

static HRESULT STDMETHODCALLTYPE enum_mt_clone(IEnumMediaTypes *iface, IEnumMediaTypes **out)
{
    CscEnumMT *e = (CscEnumMT *)iface;
    if (!out) return E_POINTER;
    CscEnumMT *c = calloc(1, sizeof *c);
    if (!c) return E_OUTOFMEMORY;
    c->iface.lpVtbl = &g_enum_mt_vtbl;
    c->ref = 1;
    c->idx = e->idx;
    c->count = e->count;
    for (ULONG i = 0; i < e->count; i++) {
        if (FAILED(copy_mt(&c->types[i], &e->types[i]))) {
            for (ULONG j = 0; j < i; j++) free_mt(&c->types[j]);
            free(c);
            return E_OUTOFMEMORY;
        }
    }
    InterlockedIncrement(&g_dll_refs);
    *out = &c->iface;
    return S_OK;
}

static IEnumMediaTypesVtbl g_enum_mt_vtbl = {
    enum_mt_qi, enum_mt_addref, enum_mt_release,
    enum_mt_next, enum_mt_skip, enum_mt_reset, enum_mt_clone
};

static HRESULT create_enum_mt_for_outpin(CscOutputPin *pin, IEnumMediaTypes **out)
{
    CscEnumMT *e = calloc(1, sizeof *e);
    if (!e) return E_OUTOFMEMORY;
    e->iface.lpVtbl = &g_enum_mt_vtbl;
    e->ref = 1;
    EnterCriticalSection(&pin->filter->cs);
    if (pin->filter->in_pin.has_mt) {
        for (ULONG i = 0; i < 3; i++) {
            if (SUCCEEDED(make_video_mt(&e->types[e->count], &pin->filter->in_pin.mt, g_subtypes[i])))
                e->count++;
        }
    }
    LeaveCriticalSection(&pin->filter->cs);
    InterlockedIncrement(&g_dll_refs);
    *out = &e->iface;
    return S_OK;
}

static HRESULT create_enum_mt_for_inpin(CscInputPin *pin, IEnumMediaTypes **out)
{
    (void)pin;
    CscEnumMT *e = calloc(1, sizeof *e);
    if (!e) return E_OUTOFMEMORY;
    e->iface.lpVtbl = &g_enum_mt_vtbl;
    e->ref = 1;
    for (ULONG i = 0; i < 3; i++) {
        e->types[i].majortype = MEDIATYPE_Video;
        e->types[i].subtype = *g_subtypes[i];
        e->types[i].bFixedSizeSamples = TRUE;
        e->types[i].formattype = FORMAT_VideoInfo;
    }
    e->count = 3;
    InterlockedIncrement(&g_dll_refs);
    *out = &e->iface;
    return S_OK;
}

/* ---- IEnumPins -------------------------------------------------------------------------------- */

typedef struct CscEnumPins {
    IEnumPins iface;
    LONG ref;
    ULONG idx;
    CscFilter *filter;
} CscEnumPins;

static IEnumPinsVtbl g_enum_pins_vtbl;

static HRESULT STDMETHODCALLTYPE enum_pins_qi(IEnumPins *iface, REFIID riid, void **ppv)
{
    if (!ppv) return E_POINTER;
    if (IsEqualIID(riid, &IID_IUnknown) || IsEqualIID(riid, &IID_IEnumPins)) {
        *ppv = iface;
        IEnumPins_AddRef(iface);
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE enum_pins_addref(IEnumPins *iface)
{
    return (ULONG)InterlockedIncrement(&((CscEnumPins *)iface)->ref);
}

static ULONG STDMETHODCALLTYPE enum_pins_release(IEnumPins *iface)
{
    CscEnumPins *e = (CscEnumPins *)iface;
    ULONG r = (ULONG)InterlockedDecrement(&e->ref);
    if (r == 0) {
        IBaseFilter_Release(&e->filter->IBaseFilter_iface);
        free(e);
        InterlockedDecrement(&g_dll_refs);
    }
    return r;
}

static HRESULT STDMETHODCALLTYPE enum_pins_next(IEnumPins *iface, ULONG c, IPin **out, ULONG *fetched)
{
    CscEnumPins *e = (CscEnumPins *)iface;
    if (!out) return E_POINTER;
    if (c > 1 && !fetched) return E_POINTER;
    IPin *pins[2] = { &e->filter->in_pin.IPin_iface, &e->filter->out_pin.IPin_iface };
    ULONG got = 0;
    while (got < c && e->idx < 2) {
        out[got] = pins[e->idx++];
        IPin_AddRef(out[got]);
        got++;
    }
    if (fetched) *fetched = got;
    return got == c ? S_OK : S_FALSE;
}

static HRESULT STDMETHODCALLTYPE enum_pins_skip(IEnumPins *iface, ULONG c)
{
    CscEnumPins *e = (CscEnumPins *)iface;
    if (e->idx + c <= 2) { e->idx += c; return S_OK; }
    e->idx = 2;
    return S_FALSE;
}

static HRESULT STDMETHODCALLTYPE enum_pins_reset(IEnumPins *iface)
{
    ((CscEnumPins *)iface)->idx = 0;
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE enum_pins_clone(IEnumPins *iface, IEnumPins **out)
{
    CscEnumPins *e = (CscEnumPins *)iface;
    if (!out) return E_POINTER;
    CscEnumPins *c = calloc(1, sizeof *c);
    if (!c) return E_OUTOFMEMORY;
    c->iface.lpVtbl = &g_enum_pins_vtbl;
    c->ref = 1;
    c->idx = e->idx;
    c->filter = e->filter;
    IBaseFilter_AddRef(&c->filter->IBaseFilter_iface);
    InterlockedIncrement(&g_dll_refs);
    *out = &c->iface;
    return S_OK;
}

static IEnumPinsVtbl g_enum_pins_vtbl = {
    enum_pins_qi, enum_pins_addref, enum_pins_release,
    enum_pins_next, enum_pins_skip, enum_pins_reset, enum_pins_clone
};

/* ---- Pixel conversion ------------------------------------------------------------------------- */

static void convert_frame(const uint8_t *src, size_t src_len, int in_bpp,
                          uint8_t *dst, size_t dst_cap, int out_bpp,
                          int width, int abs_height, size_t *out_written)
{
    size_t in_stride = ((size_t)width * (size_t)(in_bpp / 8) + 3u) & ~3u;
    size_t out_stride = ((size_t)width * (size_t)(out_bpp / 8) + 3u) & ~3u;
    size_t total_out = out_stride * (size_t)abs_height;
    if (total_out > dst_cap) {
        *out_written = 0;
        return;
    }
    if (in_bpp == out_bpp) {
        size_t n = src_len < total_out ? src_len : total_out;
        memcpy(dst, src, n);
        *out_written = n;
        return;
    }
    if (in_bpp == 24 && out_bpp == 32) {
        size_t max_rows = src_len / in_stride;
        if (max_rows > (size_t)abs_height) max_rows = (size_t)abs_height;
        for (size_t y = 0; y < max_rows; y++) {
            const uint8_t *s = src + y * in_stride;
            uint8_t *d = dst + y * out_stride;
            for (int x = 0; x < width; x++) {
                d[0] = s[0];
                d[1] = s[1];
                d[2] = s[2];
                d[3] = 0xFF;
                s += 3;
                d += 4;
            }
        }
        *out_written = total_out;
        return;
    }
    if (in_bpp == 32 && out_bpp == 24) {
        size_t max_rows = src_len / in_stride;
        if (max_rows > (size_t)abs_height) max_rows = (size_t)abs_height;
        for (size_t y = 0; y < max_rows; y++) {
            const uint8_t *s = src + y * in_stride;
            uint8_t *d = dst + y * out_stride;
            for (int x = 0; x < width; x++) {
                d[0] = s[0];
                d[1] = s[1];
                d[2] = s[2];
                s += 4;
                d += 3;
            }
        }
        *out_written = total_out;
        return;
    }
    *out_written = 0;
}

/* ---- Input Pin: IPin -------------------------------------------------------------------------- */

static HRESULT STDMETHODCALLTYPE in_qi(IPin *iface, REFIID riid, void **ppv)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    if (!ppv) return E_POINTER;
    if (IsEqualIID(riid, &IID_IUnknown) || IsEqualIID(riid, &IID_IPin)) {
        *ppv = &pin->IPin_iface;
        IBaseFilter_AddRef(&pin->filter->IBaseFilter_iface);
        return S_OK;
    }
    if (IsEqualIID(riid, &IID_IMemInputPin)) {
        *ppv = &pin->IMemInputPin_iface;
        IBaseFilter_AddRef(&pin->filter->IBaseFilter_iface);
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE in_addref(IPin *iface)
{
    return IBaseFilter_AddRef(&inpin_from_IPin(iface)->filter->IBaseFilter_iface);
}

static ULONG STDMETHODCALLTYPE in_release(IPin *iface)
{
    return IBaseFilter_Release(&inpin_from_IPin(iface)->filter->IBaseFilter_iface);
}

static HRESULT STDMETHODCALLTYPE in_connect(IPin *iface, IPin *recv, const AM_MEDIA_TYPE *pmt)
{
    (void)iface; (void)recv; (void)pmt;
    return E_UNEXPECTED;
}

static HRESULT STDMETHODCALLTYPE in_receive_connection(IPin *iface, IPin *connector, const AM_MEDIA_TYPE *pmt)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    if (!connector || !pmt) return E_POINTER;
    if (!is_valid_input_mt(pmt)) return VFW_E_TYPE_NOT_ACCEPTED;

    EnterCriticalSection(&pin->filter->cs);
    if (pin->peer) {
        LeaveCriticalSection(&pin->filter->cs);
        return VFW_E_ALREADY_CONNECTED;
    }
    HRESULT hr = copy_mt(&pin->mt, pmt);
    if (SUCCEEDED(hr)) {
        pin->has_mt = TRUE;
        pin->peer = connector;
        IPin_AddRef(connector);
    }
    LeaveCriticalSection(&pin->filter->cs);
    return hr;
}

static HRESULT STDMETHODCALLTYPE in_disconnect(IPin *iface)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    EnterCriticalSection(&pin->filter->cs);
    if (!pin->peer) {
        LeaveCriticalSection(&pin->filter->cs);
        return S_FALSE;
    }
    if (pin->filter->state != State_Stopped) {
        LeaveCriticalSection(&pin->filter->cs);
        return VFW_E_NOT_STOPPED;
    }
    IPin_Release(pin->peer);
    pin->peer = NULL;
    if (pin->alloc) {
        IMemAllocator_Release(pin->alloc);
        pin->alloc = NULL;
    }
    free_mt(&pin->mt);
    pin->has_mt = FALSE;
    LeaveCriticalSection(&pin->filter->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE in_connected_to(IPin *iface, IPin **out)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    if (!out) return E_POINTER;
    EnterCriticalSection(&pin->filter->cs);
    *out = pin->peer;
    if (*out) IPin_AddRef(*out);
    LeaveCriticalSection(&pin->filter->cs);
    return *out ? S_OK : VFW_E_NOT_CONNECTED;
}

static HRESULT STDMETHODCALLTYPE in_connection_mt(IPin *iface, AM_MEDIA_TYPE *out)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    if (!out) return E_POINTER;
    EnterCriticalSection(&pin->filter->cs);
    HRESULT hr = pin->has_mt ? copy_mt(out, &pin->mt) : VFW_E_NOT_CONNECTED;
    LeaveCriticalSection(&pin->filter->cs);
    return hr;
}

static HRESULT STDMETHODCALLTYPE in_query_pin_info(IPin *iface, PIN_INFO *info)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    if (!info) return E_POINTER;
    info->pFilter = &pin->filter->IBaseFilter_iface;
    IBaseFilter_AddRef(info->pFilter);
    info->dir = PINDIR_INPUT;
    lstrcpyW(info->achName, L"Input");
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE in_query_direction(IPin *iface, PIN_DIRECTION *dir)
{
    (void)iface;
    if (!dir) return E_POINTER;
    *dir = PINDIR_INPUT;
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE in_query_id(IPin *iface, LPWSTR *id)
{
    (void)iface;
    if (!id) return E_POINTER;
    *id = CoTaskMemAlloc(sizeof(L"Input"));
    if (!*id) return E_OUTOFMEMORY;
    memcpy(*id, L"Input", sizeof(L"Input"));
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE in_query_accept(IPin *iface, const AM_MEDIA_TYPE *pmt)
{
    (void)iface;
    return is_valid_input_mt(pmt) ? S_OK : S_FALSE;
}

static HRESULT STDMETHODCALLTYPE in_enum_mt(IPin *iface, IEnumMediaTypes **out)
{
    if (!out) return E_POINTER;
    return create_enum_mt_for_inpin(inpin_from_IPin(iface), out);
}

static HRESULT STDMETHODCALLTYPE in_query_internal(IPin *iface, IPin **pins, ULONG *n)
{
    (void)iface; (void)pins; (void)n;
    return E_NOTIMPL;
}

static HRESULT STDMETHODCALLTYPE in_eos(IPin *iface)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    EnterCriticalSection(&pin->filter->cs);
    IPin *down = pin->filter->out_pin.peer;
    if (down) IPin_AddRef(down);
    LeaveCriticalSection(&pin->filter->cs);
    HRESULT hr = S_OK;
    if (down) {
        hr = IPin_EndOfStream(down);
        IPin_Release(down);
    }
    return hr;
}

static HRESULT STDMETHODCALLTYPE in_begin_flush(IPin *iface)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    EnterCriticalSection(&pin->filter->cs);
    pin->flushing = TRUE;
    IPin *down = pin->filter->out_pin.peer;
    if (down) IPin_AddRef(down);
    LeaveCriticalSection(&pin->filter->cs);
    HRESULT hr = S_OK;
    if (down) {
        hr = IPin_BeginFlush(down);
        IPin_Release(down);
    }
    return hr;
}

static HRESULT STDMETHODCALLTYPE in_end_flush(IPin *iface)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    EnterCriticalSection(&pin->filter->cs);
    pin->flushing = FALSE;
    IPin *down = pin->filter->out_pin.peer;
    if (down) IPin_AddRef(down);
    LeaveCriticalSection(&pin->filter->cs);
    HRESULT hr = S_OK;
    if (down) {
        hr = IPin_EndFlush(down);
        IPin_Release(down);
    }
    return hr;
}

static HRESULT STDMETHODCALLTYPE in_new_segment(IPin *iface, REFERENCE_TIME start, REFERENCE_TIME stop, double rate)
{
    CscInputPin *pin = inpin_from_IPin(iface);
    EnterCriticalSection(&pin->filter->cs);
    IPin *down = pin->filter->out_pin.peer;
    if (down) IPin_AddRef(down);
    LeaveCriticalSection(&pin->filter->cs);
    HRESULT hr = S_OK;
    if (down) {
        hr = IPin_NewSegment(down, start, stop, rate);
        IPin_Release(down);
    }
    return hr;
}

static IPinVtbl g_in_pin_vtbl = {
    in_qi, in_addref, in_release,
    in_connect, in_receive_connection, in_disconnect,
    in_connected_to, in_connection_mt, in_query_pin_info,
    in_query_direction, in_query_id, in_query_accept,
    in_enum_mt, in_query_internal, in_eos,
    in_begin_flush, in_end_flush, in_new_segment
};

/* ---- Input Pin: IMemInputPin ------------------------------------------------------------------ */

static HRESULT STDMETHODCALLTYPE mem_qi(IMemInputPin *iface, REFIID riid, void **ppv)
{
    return in_qi(&inpin_from_IMemInputPin(iface)->IPin_iface, riid, ppv);
}

static ULONG STDMETHODCALLTYPE mem_addref(IMemInputPin *iface)
{
    return in_addref(&inpin_from_IMemInputPin(iface)->IPin_iface);
}

static ULONG STDMETHODCALLTYPE mem_release(IMemInputPin *iface)
{
    return in_release(&inpin_from_IMemInputPin(iface)->IPin_iface);
}

static HRESULT STDMETHODCALLTYPE mem_get_allocator(IMemInputPin *iface, IMemAllocator **out)
{
    CscInputPin *pin = inpin_from_IMemInputPin(iface);
    if (!out) return E_POINTER;
    EnterCriticalSection(&pin->filter->cs);
    if (!pin->alloc) {
        HRESULT hr = CoCreateInstance(&CLSID_MemoryAllocator, NULL, CLSCTX_INPROC_SERVER,
                                      &IID_IMemAllocator, (void **)&pin->alloc);
        if (FAILED(hr)) {
            LeaveCriticalSection(&pin->filter->cs);
            return hr;
        }
    }
    *out = pin->alloc;
    IMemAllocator_AddRef(*out);
    LeaveCriticalSection(&pin->filter->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE mem_notify_allocator(IMemInputPin *iface, IMemAllocator *alloc, BOOL ro)
{
    (void)ro;
    CscInputPin *pin = inpin_from_IMemInputPin(iface);
    if (!alloc) return E_POINTER;
    EnterCriticalSection(&pin->filter->cs);
    if (pin->alloc) IMemAllocator_Release(pin->alloc);
    pin->alloc = alloc;
    IMemAllocator_AddRef(alloc);
    LeaveCriticalSection(&pin->filter->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE mem_get_reqs(IMemInputPin *iface, ALLOCATOR_PROPERTIES *props)
{
    (void)iface; (void)props;
    return E_NOTIMPL;
}

static HRESULT STDMETHODCALLTYPE mem_receive(IMemInputPin *iface, IMediaSample *in_sample)
{
    CscInputPin *pin = inpin_from_IMemInputPin(iface);
    if (!in_sample) return E_POINTER;

    EnterCriticalSection(&pin->filter->cs);
    if (pin->flushing || pin->filter->state == State_Stopped ||
        !pin->has_mt || !pin->filter->out_pin.has_mt ||
        !pin->filter->out_pin.alloc || !pin->filter->out_pin.peer_mem) {
        LeaveCriticalSection(&pin->filter->cs);
        return S_FALSE;
    }

    const VIDEOINFOHEADER *in_vih = (const VIDEOINFOHEADER *)pin->mt.pbFormat;
    int width = (int)in_vih->bmiHeader.biWidth;
    int height = (int)in_vih->bmiHeader.biHeight;
    int abs_height = height < 0 ? -height : height;
    int in_bpp = subtype_bpp(&pin->mt.subtype);
    int out_bpp = subtype_bpp(&pin->filter->out_pin.mt.subtype);

    IMemAllocator *out_alloc = pin->filter->out_pin.alloc;
    IMemInputPin *out_mem = pin->filter->out_pin.peer_mem;
    IMemAllocator_AddRef(out_alloc);
    IMemInputPin_AddRef(out_mem);
    LeaveCriticalSection(&pin->filter->cs);

    BYTE *src = NULL;
    HRESULT hr = IMediaSample_GetPointer(in_sample, &src);
    if (FAILED(hr) || !src) {
        IMemInputPin_Release(out_mem);
        IMemAllocator_Release(out_alloc);
        return FAILED(hr) ? hr : E_FAIL;
    }
    long src_len = IMediaSample_GetActualDataLength(in_sample);
    if (src_len < 0) src_len = 0;

    REFERENCE_TIME t_start = 0, t_end = 0;
    HRESULT hr_time = IMediaSample_GetTime(in_sample, &t_start, &t_end);

    IMediaSample *out_sample = NULL;
    hr = IMemAllocator_GetBuffer(out_alloc, &out_sample,
                                 SUCCEEDED(hr_time) ? &t_start : NULL,
                                 SUCCEEDED(hr_time) ? &t_end : NULL, 0);
    if (FAILED(hr) || !out_sample) {
        IMemInputPin_Release(out_mem);
        IMemAllocator_Release(out_alloc);
        return (hr == VFW_E_NOT_COMMITTED || pin->filter->state == State_Stopped) ? S_FALSE
               : (FAILED(hr) ? hr : E_FAIL);
    }

    BYTE *dst = NULL;
    hr = IMediaSample_GetPointer(out_sample, &dst);
    long dst_cap = IMediaSample_GetSize(out_sample);
    if (SUCCEEDED(hr) && dst && dst_cap > 0) {
        size_t written = 0;
        convert_frame(src, (size_t)src_len, in_bpp, dst, (size_t)dst_cap, out_bpp, width, abs_height, &written);
        IMediaSample_SetActualDataLength(out_sample, (long)written);
        if (hr_time == S_OK) {
            IMediaSample_SetTime(out_sample, &t_start, &t_end);
        } else if (hr_time == VFW_S_NO_STOP_TIME) {
            IMediaSample_SetTime(out_sample, &t_start, NULL);
        } else {
            IMediaSample_SetTime(out_sample, NULL, NULL);
        }
        IMediaSample_SetSyncPoint(out_sample, IMediaSample_IsSyncPoint(in_sample) == S_OK);
        IMediaSample_SetPreroll(out_sample, IMediaSample_IsPreroll(in_sample) == S_OK);
        IMediaSample_SetDiscontinuity(out_sample, IMediaSample_IsDiscontinuity(in_sample) == S_OK);
        hr = IMemInputPin_Receive(out_mem, out_sample);
    }

    IMediaSample_Release(out_sample);
    IMemInputPin_Release(out_mem);
    IMemAllocator_Release(out_alloc);
    return hr;
}

static HRESULT STDMETHODCALLTYPE mem_receive_multiple(IMemInputPin *iface, IMediaSample **samples,
                                                    long count, long *processed)
{
    long done = 0;
    HRESULT hr = S_OK;
    for (long i = 0; i < count; i++) {
        hr = mem_receive(iface, samples[i]);
        if (hr != S_OK) break;
        done++;
    }
    if (processed) *processed = done;
    return hr;
}

static HRESULT STDMETHODCALLTYPE mem_receive_can_block(IMemInputPin *iface)
{
    (void)iface;
    return S_OK;
}

static IMemInputPinVtbl g_mem_input_vtbl = {
    mem_qi, mem_addref, mem_release,
    mem_get_allocator, mem_notify_allocator, mem_get_reqs,
    mem_receive, mem_receive_multiple, mem_receive_can_block
};

/* ---- Output Pin: IPin ------------------------------------------------------------------------- */

static HRESULT STDMETHODCALLTYPE out_qi(IPin *iface, REFIID riid, void **ppv)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    if (!ppv) return E_POINTER;
    if (IsEqualIID(riid, &IID_IUnknown) || IsEqualIID(riid, &IID_IPin)) {
        *ppv = &pin->IPin_iface;
        IBaseFilter_AddRef(&pin->filter->IBaseFilter_iface);
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE out_addref(IPin *iface)
{
    return IBaseFilter_AddRef(&outpin_from_IPin(iface)->filter->IBaseFilter_iface);
}

static ULONG STDMETHODCALLTYPE out_release(IPin *iface)
{
    return IBaseFilter_Release(&outpin_from_IPin(iface)->filter->IBaseFilter_iface);
}

static HRESULT try_connect_mt(CscOutputPin *pin, IPin *recv, const AM_MEDIA_TYPE *cand)
{
    HRESULT hr = IPin_ReceiveConnection(recv, &pin->IPin_iface, cand);
    if (FAILED(hr)) return hr;

    IMemInputPin *mem = NULL;
    hr = IPin_QueryInterface(recv, &IID_IMemInputPin, (void **)&mem);
    if (FAILED(hr) || !mem) {
        IPin_Disconnect(recv);
        return FAILED(hr) ? hr : VFW_E_NO_TRANSPORT;
    }

    IMemAllocator *alloc = NULL;
    hr = IMemInputPin_GetAllocator(mem, &alloc);
    if (FAILED(hr) || !alloc) {
        hr = CoCreateInstance(&CLSID_MemoryAllocator, NULL, CLSCTX_INPROC_SERVER,
                              &IID_IMemAllocator, (void **)&alloc);
    }
    if (FAILED(hr) || !alloc) {
        IMemInputPin_Release(mem);
        IPin_Disconnect(recv);
        return FAILED(hr) ? hr : E_OUTOFMEMORY;
    }

    ALLOCATOR_PROPERTIES req = {0}, actual = {0};
    IMemInputPin_GetAllocatorRequirements(mem, &req);
    if (req.cBuffers < 2) req.cBuffers = 2;
    if (req.cbBuffer < (long)cand->lSampleSize) req.cbBuffer = (long)cand->lSampleSize;
    if (req.cbAlign < 1) req.cbAlign = 1;
    hr = IMemAllocator_SetProperties(alloc, &req, &actual);
    if (SUCCEEDED(hr)) {
        hr = IMemInputPin_NotifyAllocator(mem, alloc, FALSE);
    }
    if (FAILED(hr)) {
        IMemAllocator_Release(alloc);
        IMemInputPin_Release(mem);
        IPin_Disconnect(recv);
        return hr;
    }

    EnterCriticalSection(&pin->filter->cs);
    free_mt(&pin->mt);
    hr = copy_mt(&pin->mt, cand);
    if (SUCCEEDED(hr)) {
        pin->has_mt = TRUE;
        pin->peer = recv;
        IPin_AddRef(recv);
        pin->peer_mem = mem;
        pin->alloc = alloc;
    }
    LeaveCriticalSection(&pin->filter->cs);

    if (FAILED(hr)) {
        IMemAllocator_Release(alloc);
        IMemInputPin_Release(mem);
        IPin_Disconnect(recv);
    }
    return hr;
}

static HRESULT STDMETHODCALLTYPE out_connect(IPin *iface, IPin *recv, const AM_MEDIA_TYPE *pmt)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    if (!recv) return E_POINTER;

    EnterCriticalSection(&pin->filter->cs);
    if (pin->peer) {
        LeaveCriticalSection(&pin->filter->cs);
        return VFW_E_ALREADY_CONNECTED;
    }
    if (!pin->filter->in_pin.has_mt) {
        LeaveCriticalSection(&pin->filter->cs);
        return VFW_E_NOT_CONNECTED;
    }
    AM_MEDIA_TYPE in_copy = {0};
    HRESULT hr = copy_mt(&in_copy, &pin->filter->in_pin.mt);
    LeaveCriticalSection(&pin->filter->cs);
    if (FAILED(hr)) return hr;

    /* If caller passed a partial/full media type, honor its subtype first. */
    if (pmt) {
        if (!IsEqualGUID(&pmt->majortype, &GUID_NULL) && !IsEqualGUID(&pmt->majortype, &MEDIATYPE_Video)) {
            free_mt(&in_copy);
            return VFW_E_TYPE_NOT_ACCEPTED;
        }
        if (!IsEqualGUID(&pmt->subtype, &GUID_NULL)) {
            if (!subtype_bpp(&pmt->subtype)) {
                free_mt(&in_copy);
                return VFW_E_TYPE_NOT_ACCEPTED;
            }
            AM_MEDIA_TYPE cand = {0};
            hr = make_video_mt(&cand, &in_copy, &pmt->subtype);
            if (SUCCEEDED(hr)) {
                hr = try_connect_mt(pin, recv, &cand);
                free_mt(&cand);
            }
            free_mt(&in_copy);
            return hr;
        }
    }

    /* Try RGB32, ARGB32, RGB24 in order. */
    hr = VFW_E_NO_ACCEPTABLE_TYPES;
    for (int i = 0; i < 3; i++) {
        AM_MEDIA_TYPE cand = {0};
        if (SUCCEEDED(make_video_mt(&cand, &in_copy, g_subtypes[i]))) {
            hr = try_connect_mt(pin, recv, &cand);
            free_mt(&cand);
            if (SUCCEEDED(hr)) break;
        }
    }
    free_mt(&in_copy);
    return hr;
}

static HRESULT STDMETHODCALLTYPE out_receive_connection(IPin *iface, IPin *connector, const AM_MEDIA_TYPE *pmt)
{
    (void)iface; (void)connector; (void)pmt;
    return E_UNEXPECTED;
}

static HRESULT STDMETHODCALLTYPE out_disconnect(IPin *iface)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    EnterCriticalSection(&pin->filter->cs);
    if (!pin->peer) {
        LeaveCriticalSection(&pin->filter->cs);
        return S_FALSE;
    }
    if (pin->filter->state != State_Stopped) {
        LeaveCriticalSection(&pin->filter->cs);
        return VFW_E_NOT_STOPPED;
    }
    if (pin->alloc) {
        IMemAllocator_Decommit(pin->alloc);
        IMemAllocator_Release(pin->alloc);
        pin->alloc = NULL;
    }
    if (pin->peer_mem) {
        IMemInputPin_Release(pin->peer_mem);
        pin->peer_mem = NULL;
    }
    IPin_Release(pin->peer);
    pin->peer = NULL;
    free_mt(&pin->mt);
    pin->has_mt = FALSE;
    LeaveCriticalSection(&pin->filter->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE out_connected_to(IPin *iface, IPin **out)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    if (!out) return E_POINTER;
    EnterCriticalSection(&pin->filter->cs);
    *out = pin->peer;
    if (*out) IPin_AddRef(*out);
    LeaveCriticalSection(&pin->filter->cs);
    return *out ? S_OK : VFW_E_NOT_CONNECTED;
}

static HRESULT STDMETHODCALLTYPE out_connection_mt(IPin *iface, AM_MEDIA_TYPE *out)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    if (!out) return E_POINTER;
    EnterCriticalSection(&pin->filter->cs);
    HRESULT hr = pin->has_mt ? copy_mt(out, &pin->mt) : VFW_E_NOT_CONNECTED;
    LeaveCriticalSection(&pin->filter->cs);
    return hr;
}

static HRESULT STDMETHODCALLTYPE out_query_pin_info(IPin *iface, PIN_INFO *info)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    if (!info) return E_POINTER;
    info->pFilter = &pin->filter->IBaseFilter_iface;
    IBaseFilter_AddRef(info->pFilter);
    info->dir = PINDIR_OUTPUT;
    lstrcpyW(info->achName, L"XForm Out");
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE out_query_direction(IPin *iface, PIN_DIRECTION *dir)
{
    (void)iface;
    if (!dir) return E_POINTER;
    *dir = PINDIR_OUTPUT;
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE out_query_id(IPin *iface, LPWSTR *id)
{
    (void)iface;
    if (!id) return E_POINTER;
    *id = CoTaskMemAlloc(sizeof(L"XForm Out"));
    if (!*id) return E_OUTOFMEMORY;
    memcpy(*id, L"XForm Out", sizeof(L"XForm Out"));
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE out_query_accept(IPin *iface, const AM_MEDIA_TYPE *pmt)
{
    CscOutputPin *pin = outpin_from_IPin(iface);
    if (!pmt) return E_POINTER;
    if (!IsEqualGUID(&pmt->majortype, &MEDIATYPE_Video) || !subtype_bpp(&pmt->subtype))
        return S_FALSE;
    EnterCriticalSection(&pin->filter->cs);
    BOOL ok = pin->filter->in_pin.has_mt;
    if (ok && pmt->pbFormat && pmt->cbFormat >= sizeof(VIDEOINFOHEADER)) {
        const VIDEOINFOHEADER *in_vih = (const VIDEOINFOHEADER *)pin->filter->in_pin.mt.pbFormat;
        const VIDEOINFOHEADER *q_vih = (const VIDEOINFOHEADER *)pmt->pbFormat;
        if (q_vih->bmiHeader.biWidth != in_vih->bmiHeader.biWidth ||
            q_vih->bmiHeader.biHeight != in_vih->bmiHeader.biHeight)
            ok = FALSE;
    }
    LeaveCriticalSection(&pin->filter->cs);
    return ok ? S_OK : S_FALSE;
}

static HRESULT STDMETHODCALLTYPE out_enum_mt(IPin *iface, IEnumMediaTypes **out)
{
    if (!out) return E_POINTER;
    return create_enum_mt_for_outpin(outpin_from_IPin(iface), out);
}

static HRESULT STDMETHODCALLTYPE out_query_internal(IPin *iface, IPin **pins, ULONG *n)
{
    (void)iface; (void)pins; (void)n;
    return E_NOTIMPL;
}

static HRESULT STDMETHODCALLTYPE out_unexp_void(IPin *iface) { (void)iface; return E_UNEXPECTED; }
static HRESULT STDMETHODCALLTYPE out_unexp_seg(IPin *iface, REFERENCE_TIME a, REFERENCE_TIME b, double c)
{
    (void)iface; (void)a; (void)b; (void)c;
    return E_UNEXPECTED;
}

static IPinVtbl g_out_pin_vtbl = {
    out_qi, out_addref, out_release,
    out_connect, out_receive_connection, out_disconnect,
    out_connected_to, out_connection_mt, out_query_pin_info,
    out_query_direction, out_query_id, out_query_accept,
    out_enum_mt, out_query_internal, out_unexp_void,
    out_unexp_void, out_unexp_void, out_unexp_seg
};

/* ---- IBaseFilter ------------------------------------------------------------------------------ */

static HRESULT STDMETHODCALLTYPE filter_qi(IBaseFilter *iface, REFIID riid, void **ppv)
{
    if (!ppv) return E_POINTER;
    if (IsEqualIID(riid, &IID_IUnknown) ||
        IsEqualIID(riid, &IID_IPersist) ||
        IsEqualIID(riid, &IID_IMediaFilter) ||
        IsEqualIID(riid, &IID_IBaseFilter)) {
        *ppv = iface;
        IBaseFilter_AddRef(iface);
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE filter_addref(IBaseFilter *iface)
{
    return (ULONG)InterlockedIncrement(&filter_from_IBaseFilter(iface)->ref);
}

static ULONG STDMETHODCALLTYPE filter_release(IBaseFilter *iface)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    ULONG r = (ULONG)InterlockedDecrement(&f->ref);
    if (r == 0) {
        if (f->clock) IReferenceClock_Release(f->clock);
        if (f->in_pin.peer) IPin_Release(f->in_pin.peer);
        if (f->in_pin.alloc) IMemAllocator_Release(f->in_pin.alloc);
        free_mt(&f->in_pin.mt);
        if (f->out_pin.alloc) {
            IMemAllocator_Decommit(f->out_pin.alloc);
            IMemAllocator_Release(f->out_pin.alloc);
        }
        if (f->out_pin.peer_mem) IMemInputPin_Release(f->out_pin.peer_mem);
        if (f->out_pin.peer) IPin_Release(f->out_pin.peer);
        free_mt(&f->out_pin.mt);
        DeleteCriticalSection(&f->cs);
        free(f);
        InterlockedDecrement(&g_dll_refs);
    }
    return r;
}

static HRESULT STDMETHODCALLTYPE filter_get_class_id(IBaseFilter *iface, CLSID *clsid)
{
    (void)iface;
    if (!clsid) return E_POINTER;
    *clsid = CLSID_Colour;
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_stop(IBaseFilter *iface)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    EnterCriticalSection(&f->cs);
    f->state = State_Stopped;
    if (f->in_pin.alloc) IMemAllocator_Decommit(f->in_pin.alloc);
    if (f->out_pin.alloc) IMemAllocator_Decommit(f->out_pin.alloc);
    LeaveCriticalSection(&f->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_pause(IBaseFilter *iface)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    EnterCriticalSection(&f->cs);
    HRESULT hr = S_OK;
    if (f->state == State_Stopped && f->out_pin.alloc) {
        hr = IMemAllocator_Commit(f->out_pin.alloc);
    }
    if (SUCCEEDED(hr)) f->state = State_Paused;
    LeaveCriticalSection(&f->cs);
    return hr;
}

static HRESULT STDMETHODCALLTYPE filter_run(IBaseFilter *iface, REFERENCE_TIME start)
{
    (void)start;
    CscFilter *f = filter_from_IBaseFilter(iface);
    EnterCriticalSection(&f->cs);
    HRESULT hr = S_OK;
    if (f->state == State_Stopped && f->out_pin.alloc) {
        hr = IMemAllocator_Commit(f->out_pin.alloc);
    }
    if (SUCCEEDED(hr)) f->state = State_Running;
    LeaveCriticalSection(&f->cs);
    return hr;
}

static HRESULT STDMETHODCALLTYPE filter_get_state(IBaseFilter *iface, DWORD ms, FILTER_STATE *state)
{
    (void)ms;
    CscFilter *f = filter_from_IBaseFilter(iface);
    if (!state) return E_POINTER;
    EnterCriticalSection(&f->cs);
    *state = f->state;
    LeaveCriticalSection(&f->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_set_sync_source(IBaseFilter *iface, IReferenceClock *clock)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    EnterCriticalSection(&f->cs);
    if (f->clock) IReferenceClock_Release(f->clock);
    f->clock = clock;
    if (clock) IReferenceClock_AddRef(clock);
    LeaveCriticalSection(&f->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_get_sync_source(IBaseFilter *iface, IReferenceClock **clock)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    if (!clock) return E_POINTER;
    EnterCriticalSection(&f->cs);
    *clock = f->clock;
    if (*clock) IReferenceClock_AddRef(*clock);
    LeaveCriticalSection(&f->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_enum_pins(IBaseFilter *iface, IEnumPins **out)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    if (!out) return E_POINTER;
    CscEnumPins *e = calloc(1, sizeof *e);
    if (!e) return E_OUTOFMEMORY;
    e->iface.lpVtbl = &g_enum_pins_vtbl;
    e->ref = 1;
    e->filter = f;
    IBaseFilter_AddRef(&f->IBaseFilter_iface);
    InterlockedIncrement(&g_dll_refs);
    *out = &e->iface;
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_find_pin(IBaseFilter *iface, LPCWSTR id, IPin **out)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    if (!id || !out) return E_POINTER;
    if (lstrcmpiW(id, L"Input") == 0 || lstrcmpiW(id, L"XForm In") == 0 || lstrcmpiW(id, L"In") == 0) {
        *out = &f->in_pin.IPin_iface;
        IPin_AddRef(*out);
        return S_OK;
    }
    if (lstrcmpiW(id, L"XForm Out") == 0 || lstrcmpiW(id, L"Output") == 0 || lstrcmpiW(id, L"Out") == 0) {
        *out = &f->out_pin.IPin_iface;
        IPin_AddRef(*out);
        return S_OK;
    }
    *out = NULL;
    return VFW_E_NOT_FOUND;
}

static HRESULT STDMETHODCALLTYPE filter_query_filter_info(IBaseFilter *iface, FILTER_INFO *info)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    if (!info) return E_POINTER;
    EnterCriticalSection(&f->cs);
    lstrcpynW(info->achName, f->name, MAX_FILTER_NAME);
    info->pGraph = f->graph;
    if (info->pGraph) IFilterGraph_AddRef(info->pGraph);
    LeaveCriticalSection(&f->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_join_filter_graph(IBaseFilter *iface, IFilterGraph *graph, LPCWSTR name)
{
    CscFilter *f = filter_from_IBaseFilter(iface);
    EnterCriticalSection(&f->cs);
    f->graph = graph;
    if (name) lstrcpynW(f->name, name, MAX_FILTER_NAME);
    else f->name[0] = 0;
    LeaveCriticalSection(&f->cs);
    return S_OK;
}

static HRESULT STDMETHODCALLTYPE filter_query_vendor_info(IBaseFilter *iface, LPWSTR *info)
{
    (void)iface; (void)info;
    return E_NOTIMPL;
}

static IBaseFilterVtbl g_filter_vtbl = {
    filter_qi, filter_addref, filter_release,
    filter_get_class_id,
    filter_stop, filter_pause, filter_run, filter_get_state,
    filter_set_sync_source, filter_get_sync_source,
    filter_enum_pins, filter_find_pin,
    filter_query_filter_info, filter_join_filter_graph, filter_query_vendor_info
};

static HRESULT create_csc_filter(REFIID riid, void **ppv)
{
    CscFilter *f = calloc(1, sizeof *f);
    if (!f) return E_OUTOFMEMORY;
    f->IBaseFilter_iface.lpVtbl = &g_filter_vtbl;
    f->ref = 1;
    f->state = State_Stopped;
    InitializeCriticalSection(&f->cs);
    f->in_pin.IPin_iface.lpVtbl = &g_in_pin_vtbl;
    f->in_pin.IMemInputPin_iface.lpVtbl = &g_mem_input_vtbl;
    f->in_pin.filter = f;
    f->out_pin.IPin_iface.lpVtbl = &g_out_pin_vtbl;
    f->out_pin.filter = f;
    InterlockedIncrement(&g_dll_refs);

    HRESULT hr = filter_qi(&f->IBaseFilter_iface, riid, ppv);
    filter_release(&f->IBaseFilter_iface);
    return hr;
}

/* ---- IClassFactory & DLL entry points --------------------------------------------------------- */

static HRESULT STDMETHODCALLTYPE cf_qi(IClassFactory *iface, REFIID riid, void **ppv)
{
    if (!ppv) return E_POINTER;
    if (IsEqualIID(riid, &IID_IUnknown) || IsEqualIID(riid, &IID_IClassFactory)) {
        *ppv = iface;
        return S_OK;
    }
    *ppv = NULL;
    return E_NOINTERFACE;
}

static ULONG STDMETHODCALLTYPE cf_addref(IClassFactory *iface) { (void)iface; return 2; }
static ULONG STDMETHODCALLTYPE cf_release(IClassFactory *iface) { (void)iface; return 1; }

static HRESULT STDMETHODCALLTYPE cf_create(IClassFactory *iface, IUnknown *outer, REFIID riid, void **ppv)
{
    (void)iface;
    if (!ppv) return E_POINTER;
    *ppv = NULL;
    if (outer) return CLASS_E_NOAGGREGATION;
    return create_csc_filter(riid, ppv);
}

static HRESULT STDMETHODCALLTYPE cf_lock(IClassFactory *iface, BOOL lock)
{
    (void)iface;
    if (lock) InterlockedIncrement(&g_dll_refs);
    else InterlockedDecrement(&g_dll_refs);
    return S_OK;
}

static IClassFactoryVtbl g_cf_vtbl = { cf_qi, cf_addref, cf_release, cf_create, cf_lock };
static IClassFactory g_cf = { &g_cf_vtbl };

HRESULT WINAPI DllGetClassObject(REFCLSID rclsid, REFIID riid, LPVOID *ppv)
{
    if (!ppv) return E_POINTER;
    *ppv = NULL;
    if (IsEqualCLSID(rclsid, &CLSID_Colour)) {
        return cf_qi(&g_cf, riid, ppv);
    }
    return CLASS_E_CLASSNOTAVAILABLE;
}

HRESULT WINAPI DllCanUnloadNow(void)
{
    return g_dll_refs == 0 ? S_OK : S_FALSE;
}

BOOL WINAPI DllMain(HINSTANCE inst, DWORD reason, LPVOID reserved)
{
    (void)inst; (void)reserved;
    if (reason == DLL_PROCESS_ATTACH) DisableThreadLibraryCalls(inst);
    return TRUE;
}
