// ───────────────────────────────────────────────────────────────────────────
// CAN app — vehicle CAN analysis through the round gauge's OBD relay.
//
//   car ── ELM327 BLE dongle ──(BLE)── round gauge "Round-OBD" ──(BLE)── T-Deck
//
// The dongle accepts one central and the gauge already is it, so the gauge re-serves
// the ELM327's UART over its own GATT service (esp32-round-display/round_obd_gauge,
// RELAY.md). Here the T-Deck is the CENTRAL: it types at the ELM327 through the gauge
// and takes the byte stream apart.
//
// Not a second translation unit: main.cpp includes this once, after the gateway module
// and before build_app_content(), and it uses main.cpp's statics directly.
//
// Threading, same discipline as the gateway: NimBLE callbacks run on the host task and
// do nothing but copy bytes into a ring and raise flags. can_tick() runs on the loop
// and owns every LVGL call, every SD write and every GATT write.
//
// Two views of one stream:
//   console — the lines as they arrive, for typing AT / OBD / UDS requests by hand
//   table   — one row per CAN id while a monitor (ATMA) runs: last payload, period,
//             count, and which bytes moved. "/mark" snapshots the table and hides every
//             id that has not changed since — press the button in the car, see the byte.
// ───────────────────────────────────────────────────────────────────────────
#pragma once

#define CAN_SVC_UUID   "0bd10001-7264-6f62-642d-72656c617900"
#define CAN_CMD_UUID   "0bd10002-7264-6f62-642d-72656c617900"
#define CAN_DATA_UUID  "0bd10003-7264-6f62-642d-72656c617900"
#define CAN_STAT_UUID  "0bd10004-7264-6f62-642d-72656c617900"
#define CAN_RELAY_NAME "Round-OBD"

#define CAN_RING   8192          // host task -> loop byte ring (PSRAM)
#define CAN_ROWS   128           // distinct CAN ids tracked
#define CAN_CON_N  11            // console lines kept (what fits on screen)
#define CAN_CON_W  41
#define CAN_PAGE   10            // table rows per page
#define CAN_TXQ_N  8
#define CAN_LOGBUF 8192

struct CanRow {
    uint32_t id;
    uint8_t  len, d[8];
    uint8_t  moved;              // bit i: byte i changed since the last /mark
    uint16_t per_ms;
    uint32_t cnt, last_ms, chg_ms[8];
    // event capture: what each byte was when the capture began and how often it moved
    uint8_t  cap0[8], cap_len0; bool cap_new;
    uint16_t cap_chg[8];
};

static bool        g_can_open = false;            // the app is on screen
static BLEClient  *g_can_cli = NULL;
static BLERemoteCharacteristic *g_can_cmd = NULL, *g_can_data = NULL, *g_can_stat = NULL;
static volatile bool g_can_link = false, g_can_lost = false;
static uint8_t    *g_can_ring = NULL;
static volatile uint32_t g_can_rh = 0, g_can_rt = 0, g_can_ovf = 0;
static char        g_can_stat_in[80] = "";        // last STAT from the relay
static volatile bool g_can_stat_new = false;
static CanRow     *g_can_rows = NULL;             // sorted by id (PSRAM)
static int         g_can_nrows = 0, g_can_page = 0;
static uint32_t    g_can_rowdrop = 0, g_can_frames = 0;
static bool        g_can_only_moved = false;      // after /mark: hide ids that did not change
static bool        g_can_mon = false;             // a monitor is streaming
static uint8_t     g_can_view = 0;                // 0 console, 1 table
static char        g_can_con[CAN_CON_N][CAN_CON_W + 10];
static uint8_t     g_can_con_h = 0, g_can_con_n = 0;
static char        g_can_line[100]; static uint8_t g_can_line_n = 0;
static char        g_can_txq[CAN_TXQ_N][64];
static uint8_t     g_can_txh = 0, g_can_txn = 0;
static uint32_t    g_can_tx_ms = 0, g_can_draw_ms = 0, g_can_mon_ms = 0;
static bool        g_can_dirty = true;
static char        g_can_filter[10] = "";         // last /mon id ("" = whole bus)
static lv_obj_t   *g_can_hdr = NULL, *g_can_body = NULL, *g_can_input = NULL, *g_can_monlbl = NULL;
static lv_timer_t *g_can_conn_timer = NULL;
// SD capture: every line in and out, millis-stamped, for analysis on a PC
static bool        g_can_log_on = true, g_can_log_failed = false;
static File        g_can_log_f;
static bool        g_can_log_open = false;
static char       *g_can_logbuf = NULL;
static uint32_t    g_can_log_n = 0, g_can_log_ms = 0, g_can_log_drop = 0;

// ── event capture ───────────────────────────────────────────────────────────
// The session log above records everything from app open to close. An EVENT capture is
// the slice a person cares about: "I press Cap, operate the window switch, press End".
// It gets its own file named after the label typed beside the button, holds every line
// in and out between the two presses, and ends with a per-byte summary — which ids
// moved, how many times, from what to what. A byte that changed twice (press, release)
// stands out from a counter that changed four hundred times.
// No card = no capture: an alert says so at the moment Cap is pressed.
#define CAN_CAPBUF 16384
static bool        g_can_cap_on = false;
static File        g_can_cap_f;
static char       *g_can_capbuf = NULL;
static uint32_t    g_can_cap_n = 0, g_can_cap_ms = 0, g_can_cap_t0 = 0, g_can_cap_drop = 0, g_can_cap_frames = 0, g_can_cap_bytes = 0;
static char        g_can_cap_label[24] = "";      // survives leaving and reopening the app
static char        g_can_cap_path[64] = "";
static lv_obj_t   *g_can_label_ta = NULL, *g_can_caplbl = NULL, *g_can_alert = NULL;
static lv_timer_t *g_can_alert_timer = NULL;

static void can_note(const char *s);
static void can_monitor(const char *id);

static void can_alert_close()
{
    if (g_can_alert_timer) { lv_timer_del(g_can_alert_timer); g_can_alert_timer = NULL; }
    if (g_can_alert) { lv_obj_del(g_can_alert); g_can_alert = NULL; }
}
// A modal on the top layer: tap or click anywhere on it, or wait 5 s.
static void can_alert(const char *title, const char *msg)
{
    can_alert_close();
    g_can_alert = lv_obj_create(lv_layer_top());
    lv_obj_set_size(g_can_alert, 280, 120);
    lv_obj_center(g_can_alert);
    lv_obj_set_style_bg_color(g_can_alert, lv_color_hex(0x7F1D1D), 0);
    lv_obj_set_style_border_color(g_can_alert, lv_color_hex(0xF87171), 0);
    lv_obj_set_style_border_width(g_can_alert, 2, 0);
    lv_obj_set_flex_flow(g_can_alert, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(g_can_alert, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_flag(g_can_alert, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(g_can_alert, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(g_can_alert, [](lv_event_t *) { lv_async_call([](void *) { can_alert_close(); }, NULL); }, LV_EVENT_CLICKED, NULL);
    lv_obj_t *t = lv_label_create(g_can_alert);
    lv_obj_set_style_text_font(t, &font_kr16, 0);
    lv_obj_set_style_text_color(t, lv_color_hex(0xFDE68A), 0);
    lv_label_set_text_fmt(t, LV_SYMBOL_WARNING " %s", title);
    lv_obj_t *m = lv_label_create(g_can_alert);
    lv_obj_set_style_text_font(m, &font_kr16, 0);
    lv_obj_set_style_text_color(m, lv_color_white(), 0);
    lv_obj_set_width(m, 250);
    lv_obj_set_style_text_align(m, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(m, LV_LABEL_LONG_WRAP);
    lv_label_set_text(m, msg);
    g_can_alert_timer = lv_timer_create([](lv_timer_t *) { can_alert_close(); }, 5000, NULL);
    lv_timer_set_repeat_count(g_can_alert_timer, 1);
    beep_notify();
}

static void can_cap_tee(char dir, const char *s)
{
    if (!g_can_cap_on || !g_can_capbuf) return;
    char ln[128];
    int m = snprintf(ln, sizeof(ln), "%lu %c %s\n", (unsigned long)(millis() - g_can_cap_t0), dir, s);
    if (m <= 0) return;
    if ((uint32_t)m >= sizeof(ln)) m = sizeof(ln) - 1;
    if ((uint32_t)m > CAN_CAPBUF - g_can_cap_n) { g_can_cap_drop++; return; }   // never block the stream
    memcpy(g_can_capbuf + g_can_cap_n, ln, m);
    g_can_cap_n += (uint32_t)m;
}
static void can_cap_flush(bool force)
{
    if (!g_can_cap_on || !g_can_cap_n) return;
    uint32_t now = millis();
    if (!force && g_can_cap_n < 4096 && (uint32_t)(now - g_can_cap_ms) < 1000) return;
    g_can_cap_ms = now;
    size_t w = g_can_cap_f.write((const uint8_t *)g_can_capbuf, g_can_cap_n);
    g_can_cap_bytes += (uint32_t)w;
    if (w != g_can_cap_n) Serial.printf("[can] capture short write %u/%lu\n", (unsigned)w, (unsigned long)g_can_cap_n);
    if (g_can_cap_drop) { g_can_cap_f.printf("# dropped %lu lines\n", (unsigned long)g_can_cap_drop); g_can_cap_drop = 0; }
    g_can_cap_f.flush();
    g_can_cap_n = 0;
}
static void can_cap_ui()
{
    if (g_can_caplbl) {
        lv_label_set_text(g_can_caplbl, g_can_cap_on ? LV_SYMBOL_STOP " End" : LV_SYMBOL_PLAY " Cap");
        // Colour is state: green = ready to capture, red = recording. An always-red button
        // read as "something is wrong" with the card in place.
        lv_obj_set_style_bg_color(lv_obj_get_parent(g_can_caplbl), lv_color_hex(g_can_cap_on ? 0xDC2626 : 0x15803D), 0);
    }
    g_can_dirty = true;
}

static bool can_cap_start(const char *label)
{
    if (g_can_cap_on) return true;
    if (!sd_init(true)) {                          // a press means "look again", not the cached answer
        can_alert("SD 카드 없음", "이벤트 캡처는 SD 카드에 저장됩니다.\n카드를 꽂고 다시 누르세요.");
        can_note("capture not started: no SD card");
        return false;
    }
    if (!g_can_capbuf) g_can_capbuf = (char *)heap_caps_malloc(CAN_CAPBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!g_can_capbuf) { can_alert("메모리 부족", "캡처 버퍼를 만들 수 없습니다."); return false; }
    strncpy(g_can_cap_label, label ? label : "", sizeof(g_can_cap_label) - 1); g_can_cap_label[sizeof(g_can_cap_label) - 1] = 0;
    char safe[24]; int sn = 0;                     // the label as a file-name part
    for (const char *q = g_can_cap_label; *q && sn < 20; q++)
        safe[sn++] = (isalnum((unsigned char)*q) || *q == '-' || *q == '_') ? *q : '_';
    if (!sn) { strcpy(safe, "event"); sn = 5; }
    safe[sn] = 0;
    if (!SD.exists("/logs")) SD.mkdir("/logs");
    struct tm ti; time_t tnow = time(NULL);
    if (tnow > 1704067200 && localtime_r(&tnow, &ti))
        snprintf(g_can_cap_path, sizeof(g_can_cap_path), "/logs/canev-%04d%02d%02d-%02d%02d%02d-%s.log",
                 ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec, safe);
    else {
        Preferences p; p.begin("tdeckos", false);
        uint16_t n = (uint16_t)(p.getUShort("canevn", 0) + 1); p.putUShort("canevn", n); p.end();
        snprintf(g_can_cap_path, sizeof(g_can_cap_path), "/logs/canev-%04u-%s.log", n, safe);
    }
    g_can_cap_f = SD.open(g_can_cap_path, FILE_WRITE);
    if (!g_can_cap_f) {
        can_alert("SD 저장 실패", "파일을 만들 수 없습니다.\n카드가 쓰기 가능한지 확인하세요.");
        can_note("capture not started: cannot create file");
        return false;
    }
    for (int i = 0; i < g_can_nrows; i++) {        // the "before" picture
        CanRow &r = g_can_rows[i];
        memcpy(r.cap0, r.d, 8); r.cap_len0 = r.len; r.cap_new = false; memset(r.cap_chg, 0, sizeof(r.cap_chg));
    }
    g_can_cap_n = 0; g_can_cap_drop = 0; g_can_cap_frames = 0; g_can_cap_bytes = 0;
    g_can_cap_t0 = millis(); g_can_cap_ms = g_can_cap_t0;
    g_can_cap_f.printf("# event: %s\n# start: uptime_ms=%lu epoch=%ld\n# filter: %s\n# link: %s\n"
                       "# fmt: ms_since_start dir text   dir: < from ELM327, > to ELM327, # note\n",
                       g_can_cap_label[0] ? g_can_cap_label : "(no label)", (unsigned long)g_can_cap_t0,
                       tnow > 1704067200 ? (long)tnow : 0L, g_can_filter[0] ? g_can_filter : "(whole bus)",
                       g_can_link ? g_can_stat_in : "not linked");
    g_can_cap_f.flush();
    g_can_cap_on = true;
    char b[80]; snprintf(b, sizeof(b), "capture started: %s", g_can_cap_path + 6);
    can_note(b);
    if (g_can_link && !g_can_mon) can_monitor(g_can_filter);   // an event capture wants the bus streaming
    else if (!g_can_link) can_note("not linked: only what you type is captured");
    lv_label_set_text(g_toast, LV_SYMBOL_PLAY " 캡처 중 - 동작을 수행한 뒤 End");
    can_cap_ui();
    return true;
}

static void can_cap_stop()
{
    if (!g_can_cap_on) return;
    uint32_t dur = millis() - g_can_cap_t0;
    can_cap_flush(true);
    // Summary: per id, the bytes that moved during the event, fewest changes first being
    // the interesting ones — left in id order here, sorted on the PC.
    int moved_ids = 0, new_ids = 0;
    g_can_cap_f.printf("# stop: dur_ms=%lu frames=%lu ids=%d\n# summary: id byte changes start->end   (N = id first seen during the event)\n",
                       (unsigned long)dur, (unsigned long)g_can_cap_frames, g_can_nrows);
    for (int i = 0; i < g_can_nrows; i++) {
        CanRow &r = g_can_rows[i];
        bool any = r.cap_new;
        for (int k = 0; k < 8; k++) if (r.cap_chg[k]) any = true;
        if (!any) continue;
        if (r.cap_new) new_ids++; else moved_ids++;
        for (int k = 0; k < r.len && k < 8; k++) {
            if (!r.cap_chg[k] && !r.cap_new) continue;
            g_can_cap_f.printf(r.id > 0x7FF ? "# %c %08lX b%d x%u %02X->%02X\n" : "# %c %03lX b%d x%u %02X->%02X\n",
                               r.cap_new ? 'N' : 'C', (unsigned long)r.id, k, (unsigned)r.cap_chg[k], r.cap0[k], r.d[k]);
        }
    }
    g_can_cap_f.flush();
    uint32_t sz = (uint32_t)g_can_cap_f.size();
    g_can_cap_f.close();
    g_can_cap_on = false;
    char b[96];
    snprintf(b, sizeof(b), "saved %s %luB %lus", g_can_cap_path + 6, (unsigned long)sz, (unsigned long)(dur / 1000));
    can_note(b);
    snprintf(b, sizeof(b), "%lu frames, %d ids moved, %d new", (unsigned long)g_can_cap_frames, moved_ids, new_ids);
    can_note(b);
    if (g_toast) lv_label_set_text_fmt(g_toast, LV_SYMBOL_OK " 저장됨: %s", g_can_cap_path + 6);
    can_cap_ui();
}

// ── SD capture ──────────────────────────────────────────────────────────────
static void can_log(char dir, const char *s)
{
    can_cap_tee(dir, s);                           // the event file takes the line whatever /log says
    if (!g_can_log_on || g_can_log_failed) return;
    if (!g_can_logbuf) {
        g_can_logbuf = (char *)heap_caps_malloc(CAN_LOGBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!g_can_logbuf) { g_can_log_failed = true; return; }
    }
    char ln[128];
    int m = snprintf(ln, sizeof(ln), "%lu %c %s\n", (unsigned long)millis(), dir, s);
    if (m <= 0) return;
    if ((uint32_t)m >= sizeof(ln)) m = sizeof(ln) - 1;
    if ((uint32_t)m > CAN_LOGBUF - g_can_log_n) { g_can_log_drop++; return; }   // never block
    memcpy(g_can_logbuf + g_can_log_n, ln, m);
    g_can_log_n += (uint32_t)m;
}
static void can_log_flush(bool force)
{
    if (!g_can_log_on || g_can_log_failed || !g_can_log_n) return;
    uint32_t now = millis();
    if (!force && g_can_log_n < 4096 && (uint32_t)(now - g_can_log_ms) < 2000) return;
    g_can_log_ms = now;
    if (!g_can_log_open) {
        if (!sd_init()) { g_can_log_failed = true; g_can_log_n = 0; Serial.println("[can] no SD - capture off"); return; }
        if (!SD.exists("/logs")) SD.mkdir("/logs");
        char path[48]; struct tm ti;
        if (getLocalTime(&ti, 10) && ti.tm_year > 120)
            snprintf(path, sizeof(path), "/logs/can-%04d%02d%02d-%02d%02d%02d.log",
                     ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec);
        else {
            Preferences p; p.begin("tdeckos", false);
            uint16_t bn = (uint16_t)(p.getUShort("canlogn", 0) + 1);
            p.putUShort("canlogn", bn); p.end();
            snprintf(path, sizeof(path), "/logs/can-%04u.log", bn);
        }
        g_can_log_f = SD.open(path, FILE_APPEND);
        if (!g_can_log_f) { g_can_log_failed = true; g_can_log_n = 0; Serial.println("[can] log open failed - capture off"); return; }
        g_can_log_open = true;
        g_can_log_f.print("# fmt ms dir text   dir: < from ELM327, > to ELM327, # note\n");
        Serial.printf("[can] capturing to %s\n", path);
    }
    g_can_log_f.write((const uint8_t *)g_can_logbuf, g_can_log_n);
    if (g_can_log_drop) { g_can_log_f.printf("# dropped %lu lines\n", (unsigned long)g_can_log_drop); g_can_log_drop = 0; }
    g_can_log_f.flush();
    g_can_log_n = 0;
}

// ── module scan ─────────────────────────────────────────────────────────────
// Behind a gateway the OBD port carries no bus traffic, only diagnostics. What can be
// learned there is WHO answers: /scan asks every 11-bit physical address 0x700..0x7FF
// for the default session (UDS 10 01 — the request a tester opens with; it changes
// nothing) and lists the addresses that reply, positive or negative.
// One command at a time, the next only after the ELM327's prompt: a byte sent while it
// still waits for a reply would abort that request.
static uint8_t     g_can_scan = 0;                // 0 off, 1 running
static int         g_can_scan_step = 0;
static uint16_t    g_can_scan_id = 0;             // address the last request went to
static bool        g_can_scan_req = false;        // last command was the request, not ATSH
static volatile bool g_can_prompt = false;
static char        g_can_hits[32][30];
static int         g_can_nhits = 0;
#define CAN_SCAN_INIT 4
static uint16_t    g_can_scan_lo = 0x700, g_can_scan_hi = 0x7FF;   // /scan [lo [hi]]
static uint16_t    g_can_scan_next = 0x700;
// A module that answers is asked who it is before the scan moves on, while its header
// is still set: 22 F1 87 (part number) and 22 F1 97 (system name). The replies are
// multi-frame; the ELM327 sends the flow control itself and the SD log keeps the lines.
static uint8_t     g_can_scan_extra = 0;          // identification requests still owed to this address

// ── console ─────────────────────────────────────────────────────────────────
// kind: 0 = from the ELM327, 1 = what we sent, 2 = a note from this app
static void can_con_add(uint8_t kind, const char *s)
{
    char *dst = g_can_con[(g_can_con_h + g_can_con_n) % CAN_CON_N];
    if (g_can_con_n < CAN_CON_N) g_can_con_n++; else g_can_con_h = (g_can_con_h + 1) % CAN_CON_N;
    int o = 0;
    if (kind == 1) o = snprintf(dst, CAN_CON_W + 10, "#4ADE80 ");
    if (kind == 2) o = snprintf(dst, CAN_CON_W + 10, "#FBBF24 ");
    int lim = o + CAN_CON_W - 2;
    for (; *s && o < lim; s++) dst[o++] = (*s == '#' || *s < 0x20 || *s > 0x7E) ? '.' : *s;   // '#' is the recolor escape
    if (kind) dst[o++] = '#';
    dst[o] = 0;
    g_can_dirty = true;
}
static void can_note(const char *s) { can_con_add(2, s); can_log('#', s); Serial.printf("[can] %s\n", s); }

// ── frame table ─────────────────────────────────────────────────────────────
static int can_hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }

// One monitor line -> id + payload. Accepts what an ELM327 prints with headers on:
//   "50C 00 00 02 00 00 00 00 00"      11-bit, spaces        (ATH1 ATS1)
//   "18 DA F1 10 03 22 F1 90"          29-bit, spaces
//   "50C0000020000000000"              11-bit, no spaces     (ATS0): odd length
//   "18DAF1100322F190"                 29-bit, no spaces: even length
// A lone 1-digit token after the id is the DLC (ATD1) and is skipped. Anything with a
// non-hex character ("OK", "BUFFER FULL", "NO DATA", "<RX ERROR") is not a frame.
static bool can_parse(const char *s, uint32_t &id, uint8_t *d, uint8_t &n)
{
    char tok[14][26]; int nt = 0, tl = 0; bool spaced = false;
    for (;; s++) {
        char c = *s;
        if (c == ' ' || c == 0) {
            if (tl) { tok[nt][tl] = 0; nt++; tl = 0; if (c) spaced = true; }
            if (!c) break;
            if (nt >= 14) return false;
            continue;
        }
        if (can_hexv(c) < 0 || tl >= 25) return false;
        tok[nt][tl++] = c;
    }
    if (!nt) return false;
    n = 0; id = 0;
    if (!spaced && nt == 1) {                     // packed: split by parity
        const char *p = tok[0];
        int L = strlen(p), idl = (L & 1) ? 3 : 8;
        if (L < idl + 2) return false;
        for (int i = 0; i < idl; i++) id = (id << 4) | (uint32_t)can_hexv(p[i]);
        for (int i = idl; i + 1 < L && n < 8; i += 2) d[n++] = (uint8_t)((can_hexv(p[i]) << 4) | can_hexv(p[i + 1]));
        return n > 0;
    }
    int t = 0;
    if (strlen(tok[0]) == 3) { id = strtoul(tok[0], NULL, 16); t = 1; }
    else if (strlen(tok[0]) == 8) { id = strtoul(tok[0], NULL, 16); t = 1; }
    else if (strlen(tok[0]) == 2 && nt >= 5) {    // 29-bit printed as four byte tokens
        for (int i = 0; i < 4; i++) { if (strlen(tok[i]) != 2) return false; id = (id << 8) | strtoul(tok[i], NULL, 16); }
        t = 4;
    } else return false;
    if (t < nt && strlen(tok[t]) == 1) t++;       // DLC digit
    for (; t < nt; t++) {
        if (strlen(tok[t]) != 2 || n >= 8) return false;
        d[n++] = (uint8_t)strtoul(tok[t], NULL, 16);
    }
    return n > 0;
}

static void can_frame(uint32_t id, const uint8_t *d, uint8_t n)
{
    if (!g_can_rows) {
        g_can_rows = (CanRow *)heap_caps_malloc(sizeof(CanRow) * CAN_ROWS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!g_can_rows) return;
        g_can_nrows = 0;
    }
    uint32_t now = millis();
    int lo = 0, hi = g_can_nrows;                 // binary search, rows stay sorted by id
    while (lo < hi) { int m = (lo + hi) / 2; if (g_can_rows[m].id < id) lo = m + 1; else hi = m; }
    g_can_frames++;
    if (lo < g_can_nrows && g_can_rows[lo].id == id) {
        CanRow &r = g_can_rows[lo];
        uint32_t dt = now - r.last_ms;
        r.per_ms = r.cnt > 1 ? (uint16_t)((r.per_ms * 3 + (dt > 60000 ? 60000 : dt)) / 4) : (uint16_t)(dt > 60000 ? 60000 : dt);
        for (uint8_t i = 0; i < n && i < 8; i++)
            if (i >= r.len || r.d[i] != d[i]) {
                r.chg_ms[i] = now; r.moved |= (uint8_t)(1 << i);
                if (g_can_cap_on && r.cap_chg[i] < 0xFFFF) r.cap_chg[i]++;
            }
        r.len = n; memcpy(r.d, d, n); r.cnt++; r.last_ms = now;
    } else {
        if (g_can_nrows >= CAN_ROWS) { g_can_rowdrop++; return; }
        memmove(&g_can_rows[lo + 1], &g_can_rows[lo], sizeof(CanRow) * (g_can_nrows - lo));
        CanRow &r = g_can_rows[lo];
        memset(&r, 0, sizeof(r));
        r.id = id; r.len = n; memcpy(r.d, d, n); r.cnt = 1; r.last_ms = now;
        // a brand-new id after /mark IS a change worth seeing (a module that woke up)
        if (g_can_only_moved) r.moved = 0xFF;
        if (g_can_cap_on) { r.cap_new = true; memcpy(r.cap0, d, n); r.cap_len0 = n; }
        g_can_nrows++;
    }
    g_can_dirty = true;
}

// ── link ────────────────────────────────────────────────────────────────────
// Every DATA byte the link delivered since it came up, counted before anything can drop
// it here. Beside the gauge's rx= (bytes it forwarded) in the log: equal deltas mean the
// gauge -> T-Deck hop lost nothing; a larger rx= delta means notifications went missing.
static volatile uint32_t g_can_rxbytes = 0;
static void can_data_cb(BLERemoteCharacteristic *, uint8_t *d, size_t len, bool)   // host task
{
    g_can_rxbytes = g_can_rxbytes + (uint32_t)len;
    if (!g_can_ring) return;
    for (size_t i = 0; i < len; i++) {
        uint32_t nx = (g_can_rh + 1) % CAN_RING;
        if (nx == g_can_rt) { g_can_ovf = g_can_ovf + (uint32_t)(len - i); return; }
        g_can_ring[g_can_rh] = d[i]; g_can_rh = nx;
    }
}
static void can_stat_cb(BLERemoteCharacteristic *, uint8_t *d, size_t len, bool)   // host task
{
    if (g_can_stat_new) return;                    // loop has not read the last one
    if (len > sizeof(g_can_stat_in) - 1) len = sizeof(g_can_stat_in) - 1;
    memcpy(g_can_stat_in, d, len); g_can_stat_in[len] = 0;
    g_can_stat_new = true;
}
class CanClientCB : public BLEClientCallbacks {
    void onConnect(BLEClient *) override {}
    void onDisconnect(BLEClient *) override { if (g_can_link) g_can_lost = true; g_can_link = false; }
};

static void can_write_raw(const char *b, size_t n)
{
    if (!g_can_link || !g_can_cmd) return;
    g_can_cmd->writeValue((uint8_t *)b, n, false);
}
// Queue one line for the ELM327. Paced on the loop: the relay itself only lets a
// request through every 100 ms (its CAN-safety floor) and queues six, so sending
// faster than that from here would only overflow it.
static void can_send(const char *s)
{
    if (!g_can_link) { can_note("not connected - /c"); return; }
    if (g_can_txn >= CAN_TXQ_N) { can_note("tx queue full"); return; }
    char *q = g_can_txq[(g_can_txh + g_can_txn) % CAN_TXQ_N];
    strncpy(q, s, 62); q[62] = 0;
    g_can_txn++;
}
static void can_stop()                             // any byte ends an ELM327 monitor
{
    g_can_txn = 0;
    can_write_raw("\r", 1);
    g_can_mon = false;
    can_con_add(1, "> (stop)"); can_log('>', "(stop)");
    if (g_can_monlbl) lv_label_set_text(g_can_monlbl, "Mon");
}
static void can_monitor(const char *id)
{
    // Headers on so every line starts with its id; CAN auto-formatting off so the
    // ELM327 prints all payload bytes instead of hiding what it takes for ISO-TP PCI.
    can_send("ATH1"); can_send("ATS1"); can_send("ATCAF0");
    if (id && *id) { char b[24]; snprintf(b, sizeof(b), "ATCRA %s", id); can_send(b); }
    else can_send("ATAR");
    can_send("ATMA");
    g_can_view = 1; g_can_page = 0; g_can_dirty = true;
}

static void can_disconnect(bool release)
{
    if (g_can_cli && g_can_link) {
        if (release) { can_write_raw("\r", 1); can_write_raw("!REL", 4); delay(40); }   // gauge resumes at once
        g_can_link = false;
        g_can_cli->disconnect();
    }
    g_can_link = false; g_can_lost = false; g_can_mon = false; g_can_txn = 0;
    g_can_cmd = g_can_data = g_can_stat = NULL;
    g_can_stat_in[0] = 0;
}

// Scan + connect, blocking (~4 s scan, then the connect). Runs from a one-shot LVGL
// timer so the "scanning" line is on screen first — the same shape as the Bluetooth app.
static void can_connect_run(lv_timer_t *t)
{
    lv_timer_del(t); g_can_conn_timer = NULL;
    if (!g_can_open || g_can_link) return;
    uint32_t h0 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!g_ble_inited) { BLEDevice::init("T-Deck OS"); g_ble_inited = true; }
    g_bt_on = true;
    BLEScan *s = BLEDevice::getScan();
    s->setActiveScan(true);
    BLEScanResults *res = s->start(4, false);
    if (!g_can_open) { s->clearResults(); return; }
    BLEAdvertisedDevice *dev = NULL;
    int best = -999, n = res ? res->getCount() : 0;
    for (int i = 0; i < n; i++) {
        BLEAdvertisedDevice d = res->getDevice(i);
        bool hit = (d.haveServiceUUID() && d.isAdvertisingService(BLEUUID(CAN_SVC_UUID))) ||
                   (d.haveName() && d.getName() == CAN_RELAY_NAME);
        if (hit && d.getRSSI() > best) { best = d.getRSSI(); delete dev; dev = new BLEAdvertisedDevice(d); }
    }
    s->clearResults();
    if (!dev) {
        char b[48]; snprintf(b, sizeof(b), "no relay among %d devices - /c retries", n);
        can_note(b);
        lv_label_set_text(g_toast, LV_SYMBOL_WARNING " Round-OBD 없음: 게이지 RELAY 페이지를 ON으로");
        return;
    }
    if (!g_can_cli) { g_can_cli = BLEDevice::createClient(); g_can_cli->setClientCallbacks(new CanClientCB()); }
    bool ok = g_can_cli->connectTimeout(dev, 6000);
    delete dev;
    // With the phone gateway on, the BLE lib force-starts pairing on EVERY link, this one
    // included. The gauge has no keys and no bonding, so it settles as Just Works: the
    // relay link is encrypted, nobody is asked for a number, no bond slot is used. But the
    // lib tracks "security started" in ONE static for all links, and leaving it set would
    // let the next phone connect skip its forced passkey pairing. Clear it: the gateway's
    // trust boundary must not depend on whether the CAN app happens to be open.
    if (g_gw_up) BLESecurity::resetSecurity();
    if (!ok) { can_note("connect failed - /c retries"); return; }
    BLERemoteService *sv = g_can_cli->getService(BLEUUID(CAN_SVC_UUID));
    if (sv) {
        g_can_cmd  = sv->getCharacteristic(BLEUUID(CAN_CMD_UUID));
        g_can_data = sv->getCharacteristic(BLEUUID(CAN_DATA_UUID));
        g_can_stat = sv->getCharacteristic(BLEUUID(CAN_STAT_UUID));
    }
    if (!sv || !g_can_cmd || !g_can_data) {
        can_note("relay service missing on that device");
        g_can_cli->disconnect(); g_can_cmd = g_can_data = g_can_stat = NULL;
        return;
    }
    g_can_rt = 0; g_can_rh = 0; g_can_line_n = 0; g_can_lost = false; g_can_rxbytes = 0;
    g_can_data->registerForNotify(can_data_cb);
    if (g_can_stat) {
        g_can_stat->registerForNotify(can_stat_cb);
        String v = g_can_stat->readValue();
        strncpy(g_can_stat_in, v.c_str(), sizeof(g_can_stat_in) - 1); g_can_stat_in[sizeof(g_can_stat_in) - 1] = 0;
    }
    g_can_link = true;
    char b[64];
    snprintf(b, sizeof(b), "relay linked %ddBm mtu %u", best, (unsigned)g_can_cli->getMTU());
    can_note(b);
    can_note("tap = gauge traffic. first command takes the bus");
    Serial.printf("[can] linked: heap int %lu -> %lu\n", (unsigned long)h0,
                  (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    lv_label_set_text(g_toast, LV_SYMBOL_OK " /mon [id]  /mark  /v  /rel  /help");
}
static void can_connect()
{
    if (g_can_link || g_can_conn_timer) return;
    can_note("scanning for Round-OBD (4 s)...");
    g_can_conn_timer = lv_timer_create(can_connect_run, 80, NULL);
}

// ── relay STAT ──────────────────────────────────────────────────────────────
// "v1 elm=1 hold=1 mon=0 q=0 drop=0 rx=1234 mrx=56". Fields are found by name, so their
// order does not matter and a gauge without mrx= (older firmware) simply has none.
// mrx = bytes the dongle sent since our last command while we hold it: 0 means the
// dongle is quiet; rising with no lines here means the relay lost them (see drop=).
static long can_stat_get(const char *key)          // -1 = field absent
{
    size_t kl = strlen(key);
    for (const char *p = g_can_stat_in; (p = strstr(p, key)) != NULL; p += kl)
        if ((p == g_can_stat_in || p[-1] == ' ') && p[kl] == '=') return strtol(p + kl + 1, NULL, 10);
    return -1;
}
// The header is one clipped line: the raw STAT (up to 70 chars) would push everything
// after it off the screen once REC or SCAN stands in front.
static void can_stat_short(char *out, size_t n)
{
    long elm = can_stat_get("elm"), hold = can_stat_get("hold"), q = can_stat_get("q"),
         drop = can_stat_get("drop"), rx = can_stat_get("rx"), mrx = can_stat_get("mrx");
    if (elm < 0) { snprintf(out, n, "%.24s", g_can_stat_in); return; }   // not a v1 line: show what came
    int o = snprintf(out, n, "%s%s", elm ? "" : "NO-ELM ", hold > 0 ? "hold" : "tap");
    if (q > 0 && o < (int)n)    o += snprintf(out + o, n - o, " q%ld", q);
    if (drop > 0 && o < (int)n) o += snprintf(out + o, n - o, " DROP%ld", drop);
    if (o < (int)n) { if (mrx >= 0 && hold > 0) o += snprintf(out + o, n - o, " in%ld", mrx); else o += snprintf(out + o, n - o, " rx%ld", rx); }
}

// ── rendering ───────────────────────────────────────────────────────────────
static void can_render()
{
    if (!g_can_body) return;
    static char buf[2600];
    int o = 0;
    uint32_t now = millis();
    if (g_can_view == 0) {
        for (int i = 0; i < g_can_con_n; i++)
            o += snprintf(buf + o, sizeof(buf) - o, "%s\n", g_can_con[(g_can_con_h + i) % CAN_CON_N]);
    } else {
        int shown[CAN_ROWS], ns = 0;
        for (int i = 0; i < g_can_nrows; i++) if (!g_can_only_moved || g_can_rows[i].moved) shown[ns++] = i;
        int pages = (ns + CAN_PAGE - 1) / CAN_PAGE; if (pages < 1) pages = 1;
        if (g_can_page >= pages) g_can_page = 0;
        o += snprintf(buf + o, sizeof(buf) - o, "#9CA3AF  id  payload               ms   cnt %d/%d#\n", g_can_page + 1, pages);
        for (int k = g_can_page * CAN_PAGE; k < ns && k < (g_can_page + 1) * CAN_PAGE; k++) {
            CanRow &r = g_can_rows[shown[k]];
            o += snprintf(buf + o, sizeof(buf) - o, r.id > 0x7FF ? "%08lX" : "%03lX ", (unsigned long)r.id);
            for (uint8_t i = 0; i < 8; i++) {
                if (i >= r.len) { o += snprintf(buf + o, sizeof(buf) - o, "   "); continue; }
                bool hot = r.chg_ms[i] && (uint32_t)(now - r.chg_ms[i]) < 1500;
                if (hot)                         o += snprintf(buf + o, sizeof(buf) - o, "#F87171 %02X# ", r.d[i]);
                else if (r.moved & (1 << i))     o += snprintf(buf + o, sizeof(buf) - o, "#FBBF24 %02X# ", r.d[i]);
                else                             o += snprintf(buf + o, sizeof(buf) - o, "%02X ", r.d[i]);
            }
            if (r.id > 0x7FF) o += snprintf(buf + o, sizeof(buf) - o, "%5lu\n", (unsigned long)(r.cnt % 100000));   // no room for the period
            else o += snprintf(buf + o, sizeof(buf) - o, "%4u %5lu\n", (unsigned)(r.per_ms > 9999 ? 9999 : r.per_ms), (unsigned long)(r.cnt % 100000));
            if (o > (int)sizeof(buf) - 160) break;
        }
        if (!ns) o += snprintf(buf + o, sizeof(buf) - o, g_can_only_moved ? "\n  nothing changed since /mark yet" : "\n  no frames yet - /mon or /mon <id>");
    }
    buf[o < (int)sizeof(buf) ? o : (int)sizeof(buf) - 1] = 0;
    lv_label_set_text(g_can_body, buf);
    if (g_can_hdr) {
        char st[40] = ""; if (g_can_stat_in[0]) can_stat_short(st, sizeof(st));
        if (g_can_link)
        {
            char rec[40] = "";
            if (g_can_cap_on) snprintf(rec, sizeof(rec), "REC %lus %luf | ", (unsigned long)((millis() - g_can_cap_t0) / 1000), (unsigned long)g_can_cap_frames);
            if (g_can_scan) snprintf(rec + strlen(rec), sizeof(rec) - strlen(rec), "SCAN %03X hit %d | ", g_can_scan_id, g_can_nhits);
            lv_label_set_text_fmt(g_can_hdr, "%s%s | ids %d%s%s%s", rec, st, g_can_nrows, g_can_only_moved ? " moved" : "",
                                  (g_can_log_on && !g_can_log_failed) ? " | SD" : "", g_can_ovf ? " | OVF" : "");
        }
        else
            lv_label_set_text_fmt(g_can_hdr, "%s%s", g_can_cap_on ? "REC | " : "", g_can_conn_timer ? "scanning..." : "not linked  -  /c to connect");
    }
}

// Who lives at a diagnostic address, for the 2023 Genesis G70 (IK) this was read on.
// Three kinds of evidence, strongest first:
//   name  — the module said so itself (22 F1 97): 780 AVN, 7A0 IBU
//   obdb  — it carries named signals in github.com/OBDb/genesis-G70
//   part  — its 22 F1 87 part number, matched against Hyundai parts listings by the
//           five-digit group (the suffix differs per model year); marked with '~'
// 7E0/7E1 are the OBD-standard engine/transmission. An address with no evidence shows
// "?" — on this car that is 750 791 7B6 7C4 7D2 7F1.
// No seat POSITION module answers anywhere in 700-7FF: 706/707 are ventilation and
// rear heater only.
static const char *can_addr_name(uint16_t a)
{
    switch (a) {
        case 0x706: return "~SEAT-VENT";  // 88554-G9400  ventilation ECU, front seat
        case 0x707: return "~R-SEAT-HEAT";// 89196-G9500  heater ECU, rear
        case 0x730: return "ADAS";        // obdb (no answer on this car)
        case 0x740: return "4WD";         // obdb (no answer on this car)
        case 0x755: return "~RADAR-RR";   // 99150G9010   rear corner radar RH
        case 0x770: return "IGPM";        // obdb; 91953G9611
        case 0x777: return "~TAILGATE";   // 81870G9510   power tailgate module
        case 0x780: return "AVN";         // name; 96560G9GC0
        case 0x783: return "~AMP";        // 96370G9250   external amplifier
        case 0x796: return "~REAR-CAM";   // 99240G9100   rear view camera unit
        case 0x7A0: return "IBU";         // name; obdb; 95400G9PB2
        case 0x7A1: return "~PWR-WINDOW"; // 93571G9115   power window main unit
        case 0x7A7: return "~WHEEL-SW";   // 96700G9155   steering wheel remote switch
        case 0x7B3: return "HVAC";        // obdb
        case 0x7B7: return "~RADAR-RL";   // 99140G9010   rear corner radar LH
        case 0x7C3: return "~OCCUPANT";   // 80702G9000   ODU-PODS (occupant detection)
        case 0x7C6: return "CLUSTER";     // obdb; 94063G9AD0
        case 0x7D0: return "~RADAR-F";    // 99110G9200   front radar
        case 0x7D1: return "ESC";         // obdb
        case 0x7D4: return "MDPS";        // obdb; 57700-G9300
        case 0x7D6: return "TPMS";        // obdb (no answer on this car)
        case 0x7E0: return "ENGINE";
        case 0x7E1: return "TCU";
        case 0x7E6: return "VCU";         // obdb
    }
    return "?";
}
static void can_scan_end(const char *why)
{
    if (!g_can_scan) return;
    g_can_scan = 0; g_can_txn = 0;
    char b[64]; snprintf(b, sizeof(b), "scan %s: %d module(s) answered", why, g_can_nhits);
    can_note(b);
    for (int i = 0; i < g_can_nhits; i++) can_note(g_can_hits[i]);
    if (g_can_link) can_send("ATSH 7DF");          // the 11-bit OBD default (functional) header back
    g_can_view = 0; g_can_dirty = true;
}
static void can_scan_tick()
{
    if (!g_can_scan) return;
    if (!g_can_link) { can_scan_end("aborted (link lost)"); return; }
    if (g_can_txn) return;                                            // still queued
    if (!g_can_prompt && (uint32_t)(millis() - g_can_tx_ms) < 1500) return;   // reply pending
    // The gauge leaves the ELM327 at ATSP6 (11-bit/500k) with ATE0 ATL0 ATS0 ATH0 and the
    // default adaptive 200 ms reply timeout (round_obd_gauge initOBD). The timeout stays:
    // a reply routed through the gateway must not be cut short on a clone dongle.
    static const char *init[CAN_SCAN_INIT] = { "ATAR", "ATCAF1", "ATH1", "ATS1" };
    char c[16];
    int n = g_can_scan_step++;
    g_can_scan_req = false;
    if (n < CAN_SCAN_INIT) { can_send(init[n]); return; }
    if (g_can_scan_extra) {                                           // the address that just answered
        can_send(g_can_scan_extra == 2 ? "22F187" : "22F197");
        g_can_scan_extra--;
        g_can_scan_step--;                                            // not a step: keeps ATSH/request parity
        return;
    }
    if (n & 1) {                                                      // odd step: the request itself
        snprintf(c, sizeof(c), "1001"); g_can_scan_req = true;
        can_send(c); g_can_dirty = true;
        return;
    }
    if (g_can_scan_next == 0x7DF) g_can_scan_next++;                  // functional broadcast: not an address
    if (g_can_scan_next > g_can_scan_hi) { can_scan_end("done"); return; }
    g_can_scan_id = g_can_scan_next++;
    snprintf(c, sizeof(c), "ATSH %03X", g_can_scan_id);
    can_send(c);
    g_can_dirty = true;
}

// ── loop tick ───────────────────────────────────────────────────────────────
static void can_line_in(char *ln)
{
    while (*ln == ' ') ln++;
    if (!*ln) return;
    can_log('<', ln);
    if (g_can_scan) {                              // a hex line after a request = somebody is there
        uint32_t sid; uint8_t sd[8], sn;
        if (g_can_scan_req && can_parse(ln, sid, sd, sn)) {
            if (g_can_nhits < 32) {
                // 50 01 = positive, 7F 10 xx = refused: either way a module lives here
                int k = (sn > 1 && sd[1] == 0x50) ? 1 : (sn > 1 && sd[1] == 0x7F) ? 2 : 0;
                snprintf(g_can_hits[g_can_nhits], sizeof(g_can_hits[0]), "%03X>%03lX %s %s",
                         g_can_scan_id, (unsigned long)sid, k == 1 ? "ok" : k == 2 ? "refused" : "other",
                         can_addr_name(g_can_scan_id));
                // one module answers once per request; later lines of the same reply are not new
                if (!g_can_nhits || strncmp(g_can_hits[g_can_nhits - 1], g_can_hits[g_can_nhits], 3)) g_can_nhits++;
            }
            g_can_scan_extra = 2;
            g_can_dirty = true;
        }
        return;                                    // the console keeps only the result
    }
    uint32_t id; uint8_t d[8], n;
    bool frame = g_can_mon && can_parse(ln, id, d, n);
    if (frame) { can_frame(id, d, n); if (g_can_cap_on) g_can_cap_frames++; }
    // While the table is the view, frames do not also scroll the console away: what is
    // left there is the text around them (OK, BUFFER FULL, CAN ERROR).
    if (!frame || g_can_view == 0) can_con_add(0, ln);
}
static void can_tick()
{
    if (!g_can_open) return;
    if (g_can_lost) {
        g_can_lost = false; g_can_mon = false; g_can_txn = 0;
        g_can_cmd = g_can_data = g_can_stat = NULL; g_can_stat_in[0] = 0;
        can_scan_end("aborted (link lost)");
        can_note("relay link lost - /c reconnects");
        if (g_can_monlbl) lv_label_set_text(g_can_monlbl, "Mon");
    }
    if (g_can_stat_new) {
        // On file while it can explain a silence: a monitor, a scan or an event capture.
        // ...and whenever we hold the dongle, with our own byte count and ring overflow.
        if (g_can_mon || g_can_scan || g_can_cap_on || can_stat_get("hold") > 0) {
            char b[120];
            snprintf(b, sizeof(b), "%s | td_rx=%lu td_ovf=%lu", g_can_stat_in, (unsigned long)g_can_rxbytes, (unsigned long)g_can_ovf);
            can_log('#', b);
        }
        g_can_stat_new = false; g_can_dirty = true;
    }
    // bytes -> lines. Bounded per pass so a flooding bus cannot starve LVGL or the radio.
    int budget = 2048;
    while (g_can_ring && g_can_rt != g_can_rh && budget-- > 0) {
        char c = (char)g_can_ring[g_can_rt];
        g_can_rt = (g_can_rt + 1) % CAN_RING;
        if (c == '\r' || c == '\n' || c == '>') {
            g_can_line[g_can_line_n] = 0;
            if (g_can_line_n) can_line_in(g_can_line);
            g_can_line_n = 0;
            if (c == '>') g_can_prompt = true;
            // A prompt while monitoring = the monitor ended by itself (BUFFER FULL, CAN
            // ERROR). Not within the first 400 ms though: over two BLE hops the "OK>" of the
            // command BEFORE the ATMA can still be in flight when the ATMA goes out.
            if (c == '>' && g_can_mon && (uint32_t)(millis() - g_can_mon_ms) > 400) {
                g_can_mon = false;
                if (g_can_monlbl) lv_label_set_text(g_can_monlbl, "Mon");
            }
        } else if (g_can_line_n < sizeof(g_can_line) - 1) g_can_line[g_can_line_n++] = c;
    }
    // one queued command per 150 ms
    if (g_can_txn && g_can_link && (uint32_t)(millis() - g_can_tx_ms) >= 150) {
        char *q = g_can_txq[g_can_txh];
        char u[8]; int k = 0;
        for (const char *p = q; *p && k < 7; p++) if (*p != ' ') u[k++] = (char)toupper((unsigned char)*p);
        u[k] = 0;
        bool mon = !strncmp(u, "ATMA", 4) || !strncmp(u, "ATMR", 4) || !strncmp(u, "ATMT", 4) || !strncmp(u, "STM", 3);
        char out[66]; int n = snprintf(out, sizeof(out), "%s\r", q);
        can_write_raw(out, (size_t)n);
        g_can_prompt = false;
        if (g_can_scan) can_log('>', q);            // the file gets every probe, the screen only the result
        else { char e[70]; snprintf(e, sizeof(e), "> %s", q); can_con_add(1, e); can_log('>', q); }
        if (q[0] != '!') {
            g_can_mon = mon; g_can_mon_ms = millis();
            if (g_can_monlbl) lv_label_set_text(g_can_monlbl, mon ? "Stop" : "Mon");
        }
        g_can_txh = (g_can_txh + 1) % CAN_TXQ_N; g_can_txn--;
        g_can_tx_ms = millis();
    }
    if ((g_can_dirty || g_can_view == 1 || g_can_cap_on || g_can_scan) && (uint32_t)(millis() - g_can_draw_ms) >= 250) {
        g_can_draw_ms = millis(); g_can_dirty = false;
        can_render();
    }
    can_scan_tick();
    can_log_flush(false);
    can_cap_flush(false);
}

// ── input ───────────────────────────────────────────────────────────────────
static void can_exec(const char *raw)
{
    String c = raw; c.trim();
    if (g_can_scan) { can_scan_end("stopped"); if (!c.length()) return; }   // any input ends a scan
    if (!c.length()) { if (g_can_mon) can_stop(); return; }       // bare Enter stops a monitor
    if (c[0] != '/') {                                            // everything else goes to the ELM327
        if (g_can_mon) can_stop();
        can_send(c.c_str());
        return;
    }
    String a = c.substring(1), arg = "";
    int sp = a.indexOf(' ');
    if (sp > 0) { arg = a.substring(sp + 1); arg.trim(); a = a.substring(0, sp); }
    a.toLowerCase();
    if (a == "q" || a == "exit") { lv_async_call(go_home_async, NULL); return; }
    if (a == "c") can_connect();
    else if (a == "d") { can_disconnect(true); can_note("disconnected - gauge has the dongle back"); }
    else if (a == "mon") {
        if (g_can_mon) can_stop();
        arg.toUpperCase();
        strncpy(g_can_filter, arg.c_str(), sizeof(g_can_filter) - 1); g_can_filter[sizeof(g_can_filter) - 1] = 0;
        can_monitor(g_can_filter);
    }
    else if (a == "stop") can_stop();
    else if (a == "rel") { if (g_can_mon) can_stop(); can_send("!REL"); can_note("released: gauge re-inits the ELM327"); }
    else if (a == "obd") { if (g_can_mon) can_stop(); can_send("ATAR"); can_send("ATCAF1"); can_send("ATH1"); can_send("ATS1"); }
    else if (a == "mark") {
        for (int i = 0; i < g_can_nrows; i++) g_can_rows[i].moved = 0;
        g_can_only_moved = true; g_can_view = 1; g_can_page = 0;
        can_log('#', "mark"); can_note("marked: only ids that change from now are shown");
    }
    else if (a == "all") { g_can_only_moved = false; g_can_page = 0; }
    else if (a == "n") g_can_page++;
    else if (a == "v") g_can_view ^= 1;
    else if (a == "clr") { g_can_nrows = 0; g_can_con_n = 0; g_can_frames = 0; g_can_rowdrop = 0; g_can_ovf = 0; g_can_only_moved = false; g_can_page = 0; }
    else if (a == "scan") {                                       // who answers diagnostics behind the gateway
        if (!g_can_link) { can_note("not connected - /c"); }
        else {
            if (g_can_mon) can_stop();
            long lo = 0x700, hi = 0x7FF;                          // /scan 7A0 7AF = just that range
            if (arg.length()) {
                char *e2 = NULL; lo = strtol(arg.c_str(), &e2, 16);
                hi = (e2 && *e2) ? strtol(e2, NULL, 16) : lo;
                if (lo < 0x700 || hi > 0x7FF || hi < lo) { lo = 0x700; hi = 0x7FF; }
            }
            g_can_scan_lo = (uint16_t)lo; g_can_scan_hi = (uint16_t)hi; g_can_scan_next = (uint16_t)lo;
            g_can_nhits = 0; g_can_scan_step = 0; g_can_scan_id = (uint16_t)lo; g_can_scan_req = false; g_can_scan_extra = 0;
            g_can_prompt = true; g_can_scan = 1; g_can_view = 0;
            { char b[64]; snprintf(b, sizeof(b), "scan %03lX-%03lX: 10 01, then ids. Enter stops", lo, hi); can_note(b); }
            can_note("ignition ON, car parked");
        }
    }
    else if (a == "rd") {                                         // /rd 7A0 C00B — read one DID from one module
        char ad[8] = "", did[8] = "";
        if (sscanf(arg.c_str(), "%7s %7s", ad, did) != 2 || strlen(ad) != 3 || strlen(did) != 4) can_note("usage: /rd <addr> <did>   e.g. /rd 7A0 C00B");
        else if (!g_can_link) can_note("not connected - /c");
        else {
            if (g_can_mon) can_stop();
            char b[24];
            // headers and spaces on so every line of a multi-frame reply shows its sender
            can_send("ATCAF1"); can_send("ATH1"); can_send("ATS1");
            snprintf(b, sizeof(b), "ATSH %s", ad); can_send(b);
            snprintf(b, sizeof(b), "22%s", did); can_send(b);
            g_can_view = 0;
        }
    }
    else if (a == "note") {                                       // /note 2.4 2.4 2.5 2.5 bar — a memo into the SD log
        if (arg.length()) { char b[90]; snprintf(b, sizeof(b), "NOTE %s", arg.c_str()); can_note(b); }
    }
    else if (a == "cap") {                                        // /cap [label]  — start an event capture
        if (arg.length()) { if (g_can_label_ta) lv_textarea_set_text(g_can_label_ta, arg.c_str()); can_cap_start(arg.c_str()); }
        else can_cap_start(g_can_label_ta ? lv_textarea_get_text(g_can_label_ta) : g_can_cap_label);
    }
    else if (a == "end") can_cap_stop();
    else if (a == "log") {
        g_can_log_on = !g_can_log_on; g_can_log_failed = false;
        can_note(g_can_log_on ? "SD capture on (/logs/can-*.log)" : "SD capture off");
    }
    else {
        can_con_add(2, "/c /d link   /mon [id] /stop monitor");
        can_con_add(2, "/mark /all changed-only  /n page  /v view");
        can_con_add(2, "/obd headers on  /rel give bus back");
        can_con_add(2, "/cap [label] /end  event capture to SD");
        can_con_add(2, "/scan [lo [hi]]  who answers + part no.");
        can_con_add(2, "/rd <addr> <did>  /note <text>");
        can_con_add(2, "/log SD  /clr  /q   other text -> ELM327");
        g_can_view = 0;
    }
    g_can_dirty = true;
}
static void can_input_ready(lv_event_t *e)
{
    can_exec(lv_textarea_get_text(g_can_input));
    lv_textarea_set_text(g_can_input, "");
}
static void can_view_cb(lv_event_t *e) { g_can_view ^= 1; g_can_dirty = true; }
static void can_cap_cb(lv_event_t *e)              // Cap / End button, and Enter in the label field
{
    if (g_can_cap_on) can_cap_stop();
    else can_cap_start(g_can_label_ta ? lv_textarea_get_text(g_can_label_ta) : g_can_cap_label);
}
static void can_mon_cb(lv_event_t *e)
{
    if (g_can_mon) can_stop();
    else if (g_can_link) can_monitor(g_can_filter);
    else can_connect();
}

// ── app view ────────────────────────────────────────────────────────────────
static lv_obj_t *can_small_btn(lv_obj_t *row, lv_group_t *g, const char *txt, lv_event_cb_t cb, lv_obj_t **lbl_out)
{
    lv_obj_t *b = lv_btn_create(row);
    lv_obj_set_style_pad_hor(b, 8, 0); lv_obj_set_style_pad_ver(b, 4, 0);
    lv_obj_t *l = lv_label_create(b);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_12, 0);
    lv_label_set_text(l, txt);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_group_add_obj(g, b);
    if (lbl_out) *lbl_out = l;
    return b;
}
static void can_build(lv_obj_t *parent, lv_group_t *g)
{
    if (!g_can_ring) g_can_ring = (uint8_t *)heap_caps_malloc(CAN_RING, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    g_can_open = true; g_can_dirty = true;

    lv_obj_t *row = lv_obj_create(parent);         // Back | View | Mon   (open_app adds no Back here)
    lv_obj_remove_style_all(row);
    lv_obj_set_width(row, lv_pct(100)); lv_obj_set_height(row, LV_SIZE_CONTENT);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(row, 6, 0);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    can_small_btn(row, g, LV_SYMBOL_LEFT, back_event_cb, NULL);
    can_small_btn(row, g, "View", can_view_cb, NULL);
    can_small_btn(row, g, g_can_mon ? "Stop" : "Mon", can_mon_cb, &g_can_monlbl);
    // Event capture: a label, then Cap ... End. Same row as the other buttons — the hex
    // table has no pixel rows to give away.
    g_can_label_ta = lv_textarea_create(row);
    lv_textarea_set_one_line(g_can_label_ta, true);
    lv_textarea_set_max_length(g_can_label_ta, 20);
    lv_textarea_set_placeholder_text(g_can_label_ta, "event label");
    lv_textarea_set_text(g_can_label_ta, g_can_cap_label);
    lv_obj_set_style_text_font(g_can_label_ta, &lv_font_montserrat_12, 0);
    lv_obj_set_style_pad_hor(g_can_label_ta, 4, 0); lv_obj_set_style_pad_ver(g_can_label_ta, 3, 0);
    lv_obj_set_flex_grow(g_can_label_ta, 1);
    lv_obj_add_event_cb(g_can_label_ta, can_cap_cb, LV_EVENT_READY, NULL);
    lv_group_add_obj(g, g_can_label_ta);
    can_small_btn(row, g, LV_SYMBOL_PLAY " Cap", can_cap_cb, &g_can_caplbl);
    can_cap_ui();

    g_can_hdr = lv_label_create(parent);
    lv_obj_set_width(g_can_hdr, lv_pct(100));
    lv_obj_set_style_text_font(g_can_hdr, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(g_can_hdr, lv_color_hex(0x93C5FD), 0);
    lv_label_set_long_mode(g_can_hdr, LV_LABEL_LONG_CLIP);
    lv_label_set_text(g_can_hdr, "not linked");

    g_can_body = lv_label_create(parent);
    lv_obj_set_width(g_can_body, lv_pct(100));
    lv_obj_set_flex_grow(g_can_body, 1);
    lv_obj_set_style_text_font(g_can_body, &lv_font_unscii_8, 0);     // fixed pitch: 39 columns
    lv_obj_set_style_text_color(g_can_body, lv_color_hex(0xE5E7EB), 0);
    lv_obj_set_style_text_line_space(g_can_body, 2, 0);
    lv_label_set_long_mode(g_can_body, LV_LABEL_LONG_CLIP);
    lv_label_set_recolor(g_can_body, true);
    lv_label_set_text(g_can_body, "");

    g_can_input = lv_textarea_create(parent);
    lv_textarea_set_one_line(g_can_input, true);
    lv_textarea_set_placeholder_text(g_can_input, "AT / OBD hex, or /help");
    lv_obj_set_width(g_can_input, lv_pct(100));
    lv_obj_add_event_cb(g_can_input, can_input_ready, LV_EVENT_READY, NULL);
    lv_group_add_obj(g, g_can_input);
    lv_group_focus_obj(g_can_input);

    lv_label_set_text(g_toast, LV_SYMBOL_BLUETOOTH " 게이지 RELAY=ON 필요. Enter 전송, /help");
    can_connect();
}
static void can_close()                            // from go_home(): the view is going away
{
    if (!g_can_open) return;
    g_can_open = false;
    if (g_can_conn_timer) { lv_timer_del(g_can_conn_timer); g_can_conn_timer = NULL; }
    if (g_can_scan) can_scan_end("aborted (app closed)");
    if (g_can_cap_on) { can_log('#', "app closed during capture"); can_cap_stop(); }   // never lose an open event
    can_alert_close();
    can_disconnect(true);                          // leaving the app gives the dongle back
    can_log('#', "app closed");
    can_log_flush(true);
    if (g_can_log_open) { g_can_log_f.close(); g_can_log_open = false; }
    g_can_hdr = g_can_body = g_can_input = g_can_monlbl = NULL;
    g_can_label_ta = g_can_caplbl = NULL;
}
