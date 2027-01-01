/* Exercise the real request dispatcher and event framing without changing the user's input source. */
#define main wsd_server_main
#import "../../wsd/wsd.m"
#undef main

static unsigned checks, failures;
#define CHECK(expr) do { checks++; if (!(expr)) { failures++; fprintf(stderr, "%d: %s\n", __LINE__, #expr); } } while (0)
static int peer;
static const NSRange replace = {NSNotFound, 0};

@interface HiddenWindow : WsdNSWindow
@end
@implementation HiddenWindow
- (BOOL)isKeyWindow { return YES; }
- (CGFloat)backingScaleFactor { return 2; }
@end

/* This input method starts on N and accepts a candidate on Space or Return. */
@interface TestContext : NSTextInputContext
@property unsigned calls;
@end
@implementation TestContext
- (BOOL)handleEvent:(NSEvent *)e {
  self.calls++;
  if (e.keyCode == kVK_ANSI_N)
    [self.client setMarkedText:[[NSAttributedString alloc] initWithString:@"中😀a"]
                 selectedRange:NSMakeRange(3, 1) replacementRange:replace];
  else if (e.keyCode == kVK_Escape)
    [self.client doCommandBySelector:@selector(cancelOperation:)];
  else if (e.keyCode == kVK_Space || e.keyCode == kVK_Return)
    [self.client insertText:@"你好" replacementRange:replace];
  else
    [self.client insertText:@"a" replacementRange:replace];
  return YES;
}
- (void)discardMarkedText {}
- (void)invalidateCharacterCoordinates {}
@end
@interface TestView : WsdView
@property(strong) TestContext *context;
@property BOOL asciiLayout;
@end
@implementation TestView
- (int)queryInputMethod { return !self.asciiLayout; }
- (NSTextInputContext *)inputContext { return self.context; }
@end

static void expect(uint32_t type, const void *prefix, size_t len, NSString *text) {
  struct wsd_hdr hdr = {0};
  uint8_t buf[WSD_MAX_PAYLOAD];
  NSData *utf8 = [text dataUsingEncoding:NSUTF8StringEncoding];
  CHECK(recv(peer, &hdr, sizeof(hdr), MSG_DONTWAIT) == sizeof(hdr));
  CHECK(hdr.type == type && hdr.len >= len && hdr.len <= sizeof(buf));
  if (hdr.len < len || hdr.len > sizeof(buf)) return;
  CHECK(recv(peer, buf, hdr.len, MSG_DONTWAIT) == hdr.len);
  CHECK(!memcmp(buf, prefix, len));
  if (text) {
    CHECK(hdr.len == len + utf8.length);
    if (utf8.length && hdr.len == len + utf8.length) CHECK(!memcmp(buf + len, utf8.bytes, utf8.length));
  }
}
static void expect_ime(uint32_t flags, uint32_t begin, uint32_t end, NSString *text) {
  uint32_t n = (uint32_t)[text lengthOfBytesUsingEncoding:NSUTF8StringEncoding];
  struct wsd_ev_ime_update ev = {1, flags, begin, end, flags == WSD_IME_HAS_COMP ? n : 0,
                                 flags == WSD_IME_HAS_RESULT ? n : 0};
  expect(WSD_EV_IME_UPDATE, &ev, sizeof(ev), text);
}
static void quiet(void) {
  char c;
  CHECK(recv(peer, &c, 1, MSG_DONTWAIT) < 0 && errno == EAGAIN);
}
static void key(WsdView *v, uint16_t code, NSString *chars, NSEventModifierFlags mods, BOOL down) {
  NSEvent *e = [NSEvent keyEventWithType:down ? NSEventTypeKeyDown : NSEventTypeKeyUp location:NSZeroPoint
                         modifierFlags:mods timestamp:1 windowNumber:v.window.windowNumber context:nil
                            characters:chars charactersIgnoringModifiers:chars isARepeat:NO keyCode:code];
  if (down) [v keyDown:e]; else [v keyUp:e];
}
static void raw(TestView *v, uint16_t code, NSString *chars, NSEventModifierFlags mods) {
  key(v, code, chars, mods, YES);
  CHECK([v.ww.heldKeys containsIndex:code]);
  key(v, code, chars, mods, NO);
  CHECK(![v.ww.heldKeys containsIndex:code]);
  expect(WSD_EV_KEY, &(uint32_t){1}, 4, nil);
  expect(WSD_EV_KEY, &(uint32_t){1}, 4, nil);
}
static void caret(WsdView *v, double sx, double sy) {
  NSRect got = [v firstRectForCharacterRange:NSMakeRange(0, 0) actualRange:NULL];
  NSRect want = [v.window convertRectToScreen:NSMakeRect(100 / sx, 360 - 60 / sy, 4 / sx, 20 / sy)];
  CHECK(NSEqualRects(got, want));
}

int main(void) {
  @autoreleasepool {
    [NSApplication sharedApplication];
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, pair)) return 1;
    WsdClient *client = [WsdClient new];
    client.fd = pair[0];
    peer = pair[1];
    WsdWindow *w = [WsdWindow new];
    w.windowId = 1;
    w.client = client;
    client.windows = [@{@1:w} mutableCopy];
    g_clients = [NSMutableSet setWithObject:client];
    w.window = [[HiddenWindow alloc] initWithContentRect:NSMakeRect(123, 45, 640, 360)
                          styleMask:NSWindowStyleMaskBorderless backing:NSBackingStoreBuffered defer:NO];
    w.window.releasedWhenClosed = NO;
    TestView *v = [[TestView alloc] initWithFrame:NSMakeRect(0, 0, 640, 360)];
    w.view = v;
    v.owner = w;
    v.context = [[TestContext alloc] initWithClient:v];
    w.window.contentView = v;
    g_ime_source = -1;
    raw(v, kVK_ANSI_N, @"n", 0); /* old client */
    NSMenuItem *mode = [[NSMenuItem alloc] initWithTitle:@"" action:@selector(chooseInputMode:) keyEquivalent:@""];
    mode.tag = InputUnlocked;
    CHECK(![v validateMenuItem:mode]);
    [v chooseInputMode:mode];
    struct wsd_ime_state state = {1, WSD_IME_AUTO};
    struct wsd_ime_rect rect = {1, 100, 40, 4, 20};
    [client handle:WSD_IME_SET_STATE data:(void *)&state len:sizeof(state)];
    CHECK(v.imeEnabled && ![v imeAllowed]);
    raw(v, kVK_ANSI_N, @"n", 0); /* pointer visible, no text focus */
    raw(v, kVK_ANSI_W, @"w", 0);
    state.state = WSD_IME_OPEN;
    [client handle:WSD_IME_SET_STATE data:(void *)&state len:sizeof(state)];
    CHECK([v imeAllowed] && !v.hasImeRect);
    state.state = WSD_IME_AUTO;
    [client handle:WSD_IME_SET_STATE data:(void *)&state len:sizeof(state)];
    CHECK(![v imeAllowed]);
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    CHECK([v imeAllowed]);
    w.relative = YES; raw(v, kVK_ANSI_N, @"n", 0); w.relative = NO;
    g_relative_global = YES; raw(v, kVK_ANSI_N, @"n", 0); g_relative_global = NO;
    g_cursor_hidden = 1; raw(v, kVK_ANSI_N, @"n", 0); g_cursor_hidden = 0;
    g_injecting = YES; raw(v, kVK_ANSI_N, @"n", 0); g_injecting = NO;
    v.asciiLayout = YES;
    g_ime_source = -1;
    raw(v, kVK_ANSI_N, @"n", 0);
    v.asciiLayout = NO;
    g_ime_source = -1;
    raw(v, kVK_ANSI_N, @"n", NSEventModifierFlagControl);
    raw(v, kVK_Space, @" ", 0);
    raw(v, kVK_LeftArrow, @"\uf702", 0);
    CHECK(!v.context.calls);
    raw(v, kVK_ANSI_A, @"a", 0); /* IME in English mode */
    CHECK(v.context.calls == 1);

    key(v, kVK_ANSI_N, @"n", 0, YES);
    key(v, kVK_ANSI_N, @"n", 0, NO);
    CHECK(v.hasMarkedText && NSEqualRanges(v.selectedRange, NSMakeRange(3, 1)));
    expect_ime(WSD_IME_HAS_COMP, 7, 8, @"中😀a");
    quiet();
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    g_render_fraction = 1; caret(v, 2, 2);
    g_render_fraction = 0.5; caret(v, 1, 1);
    w.fullscreen = YES;
    g_display.display_width_px = 1280;
    g_display.display_height_px = 1440;
    caret(v, 2, 4);
    w.fullscreen = NO;
    key(v, kVK_Space, @" ", 0, YES);
    key(v, kVK_Space, @" ", 0, NO);
    expect_ime(WSD_IME_HAS_RESULT, 0, 0, @"你好");
    CHECK(!v.hasMarkedText && !w.heldKeys.count);
    quiet();

    /* A nil replacement deletes only the requested part of the preedit. */
    id missingText = nil;
    [v setMarkedText:@"ni" selectedRange:NSMakeRange(2, 0) replacementRange:replace];
    expect_ime(WSD_IME_HAS_COMP, 2, 2, @"ni");
    [v setMarkedText:missingText selectedRange:NSMakeRange(0, 0) replacementRange:NSMakeRange(1, 1)];
    expect_ime(WSD_IME_HAS_COMP, 1, 1, @"n");
    [v setMarkedText:missingText selectedRange:NSMakeRange(0, 0) replacementRange:NSMakeRange(0, 1)];
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    CHECK(!v.hasMarkedText);
    quiet();

    key(v, kVK_ANSI_N, @"n", 0, YES);
    expect_ime(WSD_IME_HAS_COMP, 7, 8, @"中😀a");
    key(v, kVK_Escape, @"\033", 0, YES);
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    w.relative = YES;
    key(v, kVK_Escape, @"\033", 0, NO);
    key(v, kVK_ANSI_N, @"n", 0, NO);
    quiet(); /* no orphan releases on returning to mouse-look */
    raw(v, kVK_ANSI_N, @"n", 0);
    w.relative = NO;
    [v setMarkedText:@"ni" selectedRange:NSMakeRange(2, 0) replacementRange:replace];
    expect_ime(WSD_IME_HAS_COMP, 2, 2, @"ni");
    [w windowDidResignKey:[NSNotification notificationWithName:NSWindowDidResignKeyNotification object:w.window]];
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    expect(WSD_EV_FOCUS, &(struct wsd_window_flag){1, 0}, sizeof(struct wsd_window_flag), @"");
    CHECK(!v.hasMarkedText && !v.hasImeRect && ![v imeAllowed]);
    raw(v, kVK_ANSI_N, @"n", 0);
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    [v setMarkedText:@"n" selectedRange:NSMakeRange(1, 0) replacementRange:replace];
    expect_ime(WSD_IME_HAS_COMP, 1, 1, @"n");
    g_headless = YES; /* do not actually hide the system cursor */
    struct wsd_window_flag hide = {1, 0}, show = {1, 1};
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&hide len:sizeof(hide)];
    CHECK(![v imeAllowed]);
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&show len:sizeof(show)];
    [NSRunLoop.currentRunLoop runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.15]];
    CHECK([v imeAllowed] && v.hasMarkedText);
    quiet();
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&hide len:sizeof(hide)];
    [NSRunLoop.currentRunLoop runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.15]];
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    CHECK(!v.hasMarkedText && !v.hasImeRect);
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&show len:sizeof(show)];
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    [v setMarkedText:@"n" selectedRange:NSMakeRange(1, 0) replacementRange:replace];
    expect_ime(WSD_IME_HAS_COMP, 1, 1, @"n");
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&hide len:sizeof(hide)];
    key(v, kVK_ANSI_N, @"n", 0, YES);
    key(v, kVK_ANSI_N, @"n", 0, NO);
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    expect(WSD_EV_KEY, &(uint32_t){1}, 4, nil);
    expect(WSD_EV_KEY, &(uint32_t){1}, 4, nil);
    CHECK(![v imeAllowed]);
    g_headless = g_cursor_hide_wanted = NO;
    CHECK(![v imeAllowed]);
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    raw(v, kVK_Return, @"\r", 0);
    raw(v, kVK_ANSI_N, @"n", 0);
    CHECK(![v imeAllowed]);
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    NSEvent *click = [NSEvent mouseEventWithType:NSEventTypeLeftMouseDown location:NSMakePoint(30, 55)
                                  modifierFlags:0 timestamp:1 windowNumber:w.window.windowNumber
                                        context:nil eventNumber:0 clickCount:1 pressure:1];
    [v mouseDown:click];
    expect(WSD_EV_BUTTON, &(uint32_t){1}, 4, nil);
    CHECK(![v imeAllowed]);
    raw(v, kVK_ANSI_N, @"n", 0);
    /* A game drawing its own controls can be opted in without a caret or a hotkey. */
    CHECK([v validateMenuItem:mode] && mode.state == NSControlStateValueOff);
    [v chooseInputMode:mode];
    CHECK([v validateMenuItem:mode] && mode.state == NSControlStateValueOn);
    CHECK([v imeAllowed] && !v.hasImeRect);
    NSRect anchor = [v firstRectForCharacterRange:NSMakeRange(0, 0) actualRange:NULL];
    CHECK(NSEqualRects(anchor, [w.window convertRectToScreen:NSMakeRect(30, 55, 1, 16)]));
    /* VRChat can draw its own pointer. No caret, no open request, hidden system cursor. */
    g_headless = YES;
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&hide len:sizeof(hide)];
    g_cursor_hidden = 1;
    CHECK([v imeAllowed] && !v.hasImeRect && !v.imeOpen);
    /* Switching sources in a custom control need not cause a Win32 focus change. */
    v.asciiLayout = YES;
    raw(v, kVK_ANSI_N, @"n", 0);
    CHECK(g_ime_source == 0);
    v.asciiLayout = NO;
    key(v, kVK_ANSI_N, @"n", 0, YES);
    CHECK(g_ime_source == 1);
    key(v, kVK_ANSI_N, @"n", 0, NO);
    expect_ime(WSD_IME_HAS_COMP, 7, 8, @"中😀a");
    [NSRunLoop.currentRunLoop runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.15]];
    CHECK(v.hasMarkedText);
    quiet();
    /* Return selects a candidate. Only a subsequent Return may reach chat. */
    key(v, kVK_Return, @"\r", 0, YES);
    key(v, kVK_Return, @"\r", 0, NO);
    expect_ime(WSD_IME_HAS_RESULT, 0, 0, @"你好");
    quiet();
    raw(v, kVK_Return, @"\r", 0);
    /* Returning to mouse-look mid-composition must cancel the preedit. A stalled
     * window takes the request without changing the system pointer association. */
    key(v, kVK_ANSI_N, @"n", 0, YES);
    expect_ime(WSD_IME_HAS_COMP, 7, 8, @"中😀a");
    w.stalled = YES;
    g_headless = NO;
    struct wsd_window_flag capture = {1, 1};
    [client handle:WSD_RELATIVE_MOUSE data:(void *)&capture len:sizeof(capture)];
    CHECK(w.relative && !g_relative_global && !v.hasMarkedText);
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    key(v, kVK_ANSI_N, @"n", 0, NO);
    quiet();
    raw(v, kVK_ANSI_W, @"w", 0);
    g_headless = YES;
    w.relative = w.stalled = NO;
    g_relative_global = YES; raw(v, kVK_ANSI_N, @"n", 0); g_relative_global = NO;
    raw(v, kVK_ANSI_N, @"n", NSEventModifierFlagCommand);
    mode.tag = InputAutomatic;
    [v chooseInputMode:mode];
    raw(v, kVK_ANSI_N, @"n", 0);
    mode.tag = InputUnlocked;
    [v chooseInputMode:mode];
    g_cursor_hidden = 0;
    [client handle:WSD_CURSOR_VISIBLE data:(void *)&show len:sizeof(show)];
    g_headless = NO;
    w.relative = YES; raw(v, kVK_ANSI_N, @"n", 0); w.relative = NO;
    key(v, kVK_ANSI_N, @"n", 0, YES);
    expect_ime(WSD_IME_HAS_COMP, 7, 8, @"中😀a");
    mode.tag = InputRawKeys;
    [v chooseInputMode:mode];
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    key(v, kVK_ANSI_N, @"n", 0, NO);
    quiet();
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    raw(v, kVK_ANSI_N, @"n", 0);
    mode.tag = InputAutomatic;
    [v chooseInputMode:mode];
    CHECK([v imeAllowed]);
    NSString *longText = [@"" stringByPaddingToLength:4071 withString:@"a" startingAtIndex:0];
    [v insertText:[longText stringByAppendingString:@"😀"] replacementRange:replace];
    expect_ime(WSD_IME_HAS_RESULT, 0, 0, longText);
    expect_ime(WSD_IME_HAS_RESULT, 0, 0, @"😀");
    [v setMarkedText:@"n" selectedRange:NSMakeRange(1, 0) replacementRange:replace];
    expect_ime(WSD_IME_HAS_COMP, 1, 1, @"n");
    state.state = WSD_IME_OFF;
    [client handle:WSD_IME_SET_STATE data:(void *)&state len:sizeof(state)];
    expect_ime(WSD_IME_HAS_COMP, 0, 0, @"");
    CHECK(![v validateMenuItem:mode]);
    g_ime_disabled = YES;
    state.state = WSD_IME_OPEN;
    [client handle:WSD_IME_SET_STATE data:(void *)&state len:sizeof(state)];
    [client handle:WSD_IME_SET_RECT data:(void *)&rect len:sizeof(rect)];
    CHECK(![v imeAllowed] && !v.hasImeRect);
    [v insertText:@"x" replacementRange:replace];
    quiet();
    [w.window close];
    close(peer);
    close(client.fd);
    printf("wsd ime: %u checks, %u failures\n", checks, failures);
    return failures != 0;
  }
}
