/*
 * httpd — minimal HTTP control server (port 80).
 *
 * Purpose: remote control of the companion from any browser, also over
 * slow links. Designed for low bandwidth and a small footprint:
 *
 *  - one connection at a time, HTTP/1.0 style, "Connection: close"
 *  - static buffers only (single session), nothing on the heap
 *  - the control page is ~2 KB, sent with Cache-Control + ETag so a
 *    browser normally fetches it once and afterwards gets a 304
 *  - no periodic polling; status is fetched on load, after a command
 *    and on request
 *  - commands answer "204 No Content" (no body at all)
 *
 * Endpoints:
 *   GET  /            control page (HTML, cacheable)
 *   GET  /s           status as compact JSON
 *   GET  /o           OSD bitmap, 1024 bytes raw: 128x64 pixels in the
 *                     usual 128x64 OLED layout (8 pages of 128 bytes,
 *                     one byte = vertical column of 8 pixels, LSB on top)
 *   POST /k?e=<key>   OSD key: up down left right select back pgup pgdn
 *                     osd (toggle OSD) sys (open system menu)
 *   POST /a?n=<name>  run a core config action by name (e.g. reset)
 *
 * Example: curl -X POST 'http://<ip>/a?n=reset'
 *
 * Plaintext, no authentication: same LAN threat model as ftpd/telnetd.
 * Keys are injected through the menu queue exactly like USB keyboard
 * events, so the menu task stays the only one driving the OSD.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>

#include "lwip/sockets.h"
#include "lwip/netif.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "debug.h"
#include "config.h"
#include "sysctrl.h"
#include "sdc.h"
#include "osd.h"
#include "menu.h"

#include "httpd.h"

#define HTTP_PORT             80
#define HTTPD_STACK_WORDS     1024
#define REQ_MAX               768    /* request line + headers we look at */
#define OUT_MAX               256    /* buffered response writer           */
#define ARG_MAX               48     /* decoded query argument             */

/* changes whenever this file is rebuilt, i.e. whenever the page may have */
#define PAGE_ETAG             "\"" __DATE__ " " __TIME__ "\""

/* ---- the control page ---------------------------------------------------- */
static const char page[] =
"<!DOCTYPE html><html><head><meta charset=utf-8>"
"<meta name=viewport content=\"width=device-width,initial-scale=1\">"
"<link rel=icon href=\"data:,\"><title>MiSTle</title><style>"
"body{font:16px sans-serif;max-width:22em;margin:auto;padding:.5em}"
"#p{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}"
"button{font-size:1.1em;padding:.5em .3em;margin:2px}"
"canvas{width:100%;image-rendering:pixelated;background:#000;margin-bottom:4px}"
".off{opacity:.4}"
"pre{background:#eee;padding:.5em;white-space:pre-wrap;font-size:.85em}"
"</style></head><body><h3 id=t>MiSTle</h3>"
"<canvas id=o width=128 height=64></canvas><div id=p>"
"<button onclick=k('pgup')>PgUp</button>"
"<button onclick=k('up')>&uarr;</button>"
"<button onclick=k('pgdn')>PgDn</button>"
"<button onclick=k('left')>&larr;</button>"
"<button onclick=k('select')>OK</button>"
"<button onclick=k('right')>&rarr;</button>"
"<button onclick=k('back')>Back</button>"
"<button onclick=k('down')>&darr;</button>"
"<button onclick=k('osd')>OSD</button>"
"</div><button onclick=k('sys')>System menu</button>"
"<p id=a></p>"
"<button onclick=s()>Refresh</button>"
"<script>"
"var T,U,M={ArrowUp:'up',ArrowDown:'down',ArrowLeft:'left',ArrowRight:'right',"
"Enter:'select',Escape:'back',Backspace:'back',PageUp:'pgup',PageDown:'pgdn',F12:'osd'};"
"function $(i){return document.getElementById(i)}"
"function P(u){return fetch(u,{method:'POST'}).then(function(r){"
"clearTimeout(U);U=setTimeout(o,250);"
"clearTimeout(T);T=setTimeout(s,700)})}"
"function k(e){P('/k?e='+e)}"
"function o(){fetch('/o').then(function(r){return r.arrayBuffer()}).then(function(b){"
"var d=new Uint8Array(b),c=$('o').getContext('2d'),m=c.createImageData(128,64),"
"p=m.data,x,y,v;for(y=0;y<64;y++)for(x=0;x<128;x++){"
"v=d[(y>>3)*128+x]>>(y&7)&1?255:0;p.set([v,v,v,255],(y*128+x)*4)}"
"c.putImageData(m,0,0)}).catch(function(){})}"
"function s(){fetch('/s').then(function(r){return r.json()}).then(function(j){"
"$('o').className=j.osd?'':'off';o();"
"$('t').textContent=(j.core||'MiSTle')+' '+(j.ver||'');"
"})}"
"document.onkeydown=function(e){var m=M[e.key];if(m){e.preventDefault();k(m)}};"
"s()</script></body></html>";

/* ---- static session state (one client at a time) ------------------------- */
static char s_req[REQ_MAX + 1];
static char s_out[OUT_MAX];
static int  s_out_len;
static bool s_peer_dead;

/* ---- output helpers ------------------------------------------------------ */
static void raw_send(int fd, const void *buf, int len)
{
    const char *p = buf;
    while (len > 0 && !s_peer_dead) {
        int n = lwip_send(fd, p, len, 0);
        if (n <= 0) {                  /* error or SO_SNDTIMEO expired */
            s_peer_dead = true;
            return;
        }
        p += n;
        len -= n;
    }
}

static void out_flush(int fd)
{
    if (s_out_len) {
        raw_send(fd, s_out, s_out_len);
        s_out_len = 0;
    }
}

static void out_mem(int fd, const char *s, int len)
{
    while (len > 0) {
        int n = OUT_MAX - s_out_len;
        if (n > len)
            n = len;
        memcpy(s_out + s_out_len, s, n);
        s_out_len += n;
        s += n;
        len -= n;
        if (s_out_len == OUT_MAX)
            out_flush(fd);
    }
}

static void out_str(int fd, const char *s)
{
    out_mem(fd, s, (int)strlen(s));
}

/* JSON string literal incl. quotes; NULL becomes null */
static void out_json_str(int fd, const char *s)
{
    if (!s) {
        out_str(fd, "null");
        return;
    }
    out_mem(fd, "\"", 1);
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') {
            char e[2] = { '\\', (char)c };
            out_mem(fd, e, 2);
        } else if (c < 0x20) {
            char e[8];
            snprintf(e, sizeof(e), "\\u%04x", c);
            out_str(fd, e);
        } else
            out_mem(fd, (const char *)&c, 1);
    }
    out_mem(fd, "\"", 1);
}

static void out_header(int fd, const char *status, const char *type,
                       const char *extra)
{
    out_str(fd, "HTTP/1.0 ");
    out_str(fd, status);
    out_str(fd, "\r\nConnection: close\r\n");
    if (type) {
        out_str(fd, "Content-Type: ");
        out_str(fd, type);
        out_str(fd, "\r\n");
    }
    if (extra)
        out_str(fd, extra);
    out_str(fd, "\r\n");
}

/* complete response with a short plain text body (or none) */
static void reply(int fd, const char *status, const char *body)
{
    out_header(fd, status, body ? "text/plain" : NULL, NULL);
    if (body)
        out_str(fd, body);
    out_flush(fd);
}

/* ---- request helpers ----------------------------------------------------- */
static char lc(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c + 'a' - 'A') : c;
}

/* value of header 'name' (lowercase, incl. ':'), or NULL; terminated at CR */
static const char *find_header(const char *hdrs, const char *name)
{
    size_t nl = strlen(name);
    for (const char *l = hdrs; l && *l; ) {
        size_t i = 0;
        while (i < nl && l[i] && lc(l[i]) == name[i])
            i++;
        if (i == nl) {
            l += nl;
            while (*l == ' ' || *l == '\t')
                l++;
            return l;
        }
        l = strchr(l, '\n');
        if (l)
            l++;
    }
    return NULL;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c = lc(c);
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* fetch and url-decode query parameter 'key'; false if absent/too long */
static bool query_arg(const char *query, const char *key, char *out, size_t cap)
{
    size_t kl = strlen(key);
    for (const char *p = query; p && *p; ) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            size_t n = 0;
            for (p += kl + 1; *p && *p != '&'; p++) {
                int c = (unsigned char)*p;
                if (c == '+')
                    c = ' ';
                else if (c == '%' && hexval(p[1]) >= 0 && hexval(p[2]) >= 0) {
                    c = hexval(p[1]) * 16 + hexval(p[2]);
                    p += 2;
                }
                if (n + 1 >= cap)
                    return false;
                out[n++] = (char)c;
            }
            out[n] = '\0';
            return true;
        }
        p = strchr(p, '&');
        if (p)
            p++;
    }
    return false;
}

/* ---- handlers ------------------------------------------------------------ */
static void handle_page(int fd, const char *hdrs)
{
    const char *inm = find_header(hdrs, "if-none-match:");
    if (inm && !strncmp(inm, PAGE_ETAG, sizeof(PAGE_ETAG) - 1)) {
        out_header(fd, "304 Not Modified", NULL, "ETag: " PAGE_ETAG "\r\n");
        out_flush(fd);
        return;
    }

    char extra[96];
    snprintf(extra, sizeof(extra),
             "Cache-Control: max-age=3600\r\nETag: %s\r\nContent-Length: %u\r\n",
             PAGE_ETAG, (unsigned)(sizeof(page) - 1));
    out_header(fd, "200 OK", "text/html", extra);
    out_flush(fd);
    raw_send(fd, page, sizeof(page) - 1);
}

static void handle_status(int fd)
{
    char num[16];
    bool first;

    out_header(fd, "200 OK", "application/json", "Cache-Control: no-store\r\n");

    out_str(fd, "{\"core\":");
    out_json_str(fd, cfg ? cfg->name : NULL);
    out_str(fd, ",\"ver\":");
    out_json_str(fd, cfg ? cfg->version : NULL);
    out_str(fd, osd_is_visible() ? ",\"osd\":1" : ",\"osd\":0");

    /* mounted disk/rom images, keyed by drive index */
    out_str(fd, ",\"img\":{");
    first = true;
    for (int d = 0; d < MAX_DRIVES + MAX_IMAGES; d++) {
        const char *name = sdc_get_image_name(d);
        if (!name || !*name)
            continue;
        snprintf(num, sizeof(num), "%s\"%d\":", first ? "" : ",", d);
        out_str(fd, num);
        out_json_str(fd, name);
        first = false;
    }
    out_str(fd, "}}");
    out_flush(fd);
}

static void handle_osd(int fd)
{
    out_header(fd, "200 OK", "application/octet-stream",
               "Cache-Control: no-store\r\nContent-Length: 1024\r\n");
    out_flush(fd);
    raw_send(fd, osd_get_bitmap(), 128 * 8);
}

static const struct {
    const char *name;
    long event;
} keys[] = {
    { "up",     MENU_EVENT_UP     },
    { "down",   MENU_EVENT_DOWN   },
    { "left",   MENU_EVENT_LEFT   },
    { "right",  MENU_EVENT_RIGHT  },
    { "select", MENU_EVENT_SELECT },
    { "back",   MENU_EVENT_BACK   },
    { "pgup",   MENU_EVENT_PGUP   },
    { "pgdn",   MENU_EVENT_PGDOWN },
    { "osd",    MENU_EVENT_TOGGLE },
    { "sys",    MENU_EVENT_SYSTEM },
};

static void handle_key(int fd, const char *query)
{
    char arg[ARG_MAX];
    if (!query_arg(query, "e", arg, sizeof(arg))) {
        reply(fd, "400 Bad Request", "missing e=\n");
        return;
    }
    for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        if (!strcmp(arg, keys[i].name)) {
            menu_notify(keys[i].event);
            /* a press without release would start the key repeat timer */
            menu_notify(MENU_EVENT_KEY_RELEASE);
            reply(fd, "204 No Content", NULL);
            return;
        }
    }
    reply(fd, "404 Not Found", "unknown key\n");
}

static void handle_action(int fd, const char *query)
{
    char arg[ARG_MAX];
    if (!query_arg(query, "n", arg, sizeof(arg))) {
        reply(fd, "400 Bad Request", "missing n=\n");
        return;
    }
    config_action_t *a = cfg ? config_get_action(arg) : NULL;
    if (!a) {
        reply(fd, "404 Not Found", "unknown action\n");
        return;
    }
    /* answer first: actions may contain delays, the client needn't wait */
    reply(fd, "204 No Content", NULL);
    debugf("HTTP: running action '%s'", arg);
    sys_run_action(a);
}

/* ---- session ------------------------------------------------------------- */
static void session(int fd)
{
    int len = 0;
    char *hdr_end = NULL;

    s_peer_dead = false;
    s_out_len = 0;

    /* read until the end of the header block (or our buffer is full) */
    while (len < REQ_MAX) {
        int r = lwip_recv(fd, s_req + len, REQ_MAX - len, 0);
        if (r <= 0)
            break;                     /* closed, error or SO_RCVTIMEO */
        len += r;
        s_req[len] = '\0';
        if ((hdr_end = strstr(s_req, "\r\n\r\n")) != NULL ||
            (hdr_end = strstr(s_req, "\n\n")) != NULL)
            break;
    }
    s_req[len] = '\0';

    /* request line: METHOD SP TARGET SP VERSION */
    char *eol = strchr(s_req, '\n');
    if (!eol) {
        if (len)
            reply(fd, "400 Bad Request", NULL);
        return;
    }
    *eol = '\0';
    const char *hdrs = eol + 1;

    char *method = s_req;
    char *target = strchr(method, ' ');
    if (!target) {
        reply(fd, "400 Bad Request", NULL);
        return;
    }
    *target++ = '\0';
    char *sp = strchr(target, ' ');
    if (sp)
        *sp = '\0';
    else if ((sp = strchr(target, '\r')) != NULL)
        *sp = '\0';                    /* HTTP/0.9 style "GET /" */

    char *query = strchr(target, '?');
    if (query)
        *query++ = '\0';

    bool get = !strcmp(method, "GET");
    bool post = !strcmp(method, "POST");

    if (!strcmp(target, "/") || !strcmp(target, "/index.html")) {
        if (get) handle_page(fd, hdrs);
        else     reply(fd, "405 Method Not Allowed", NULL);
    } else if (!strcmp(target, "/s")) {
        if (get) handle_status(fd);
        else     reply(fd, "405 Method Not Allowed", NULL);
    } else if (!strcmp(target, "/o")) {
        if (get) handle_osd(fd);
        else     reply(fd, "405 Method Not Allowed", NULL);
    } else if (!strcmp(target, "/k")) {
        /* POST only, so link prefetchers/crawlers can't press keys */
        if (post) handle_key(fd, query);
        else      reply(fd, "405 Method Not Allowed", NULL);
    } else if (!strcmp(target, "/a")) {
        if (post) handle_action(fd, query);
        else      reply(fd, "405 Method Not Allowed", NULL);
    } else
        reply(fd, "404 Not Found", NULL);
}

/* Close gracefully: closing with unread data (e.g. a POST body we never
 * read) makes lwIP send RST, which may destroy the response in flight. */
static void finish(int fd)
{
    struct timeval tv = { .tv_sec = 0, .tv_usec = 200 * 1000 };
    lwip_setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    lwip_shutdown(fd, SHUT_WR);
    for (int i = 0; i < 8; i++)        /* bounded: at most ~1.6 s */
        if (lwip_recv(fd, s_req, REQ_MAX, 0) <= 0)
            break;
    lwip_close(fd);
}

static void httpd_thread(void *arg)
{
    (void)arg;
    /* lwIP core init must have finished before the socket API is touched
     * (see telnetd.c for the gory details) */
    while (netif_default == NULL)
        vTaskDelay(pdMS_TO_TICKS(200));

    int lfd = lwip_socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0) {
        debugf("HTTP: socket failed");
        vTaskDelete(NULL);
    }
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = PP_HTONS(HTTP_PORT);
    sa.sin_addr.s_addr = PP_HTONL(INADDR_ANY);
    int one = 1;
    lwip_setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (lwip_bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) < 0 ||
        lwip_listen(lfd, 2) < 0) {
        debugf("HTTP: bind/listen failed");
        lwip_close(lfd);
        vTaskDelete(NULL);
    }
    debugf("HTTP: LISTENING ON PORT %d", HTTP_PORT);

    for (;;) {
        int fd = lwip_accept(lfd, NULL, NULL);
        if (fd < 0) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        /* Slow links need some slack, but a stalled or half-open peer
         * must never wedge this single-session server. */
        struct timeval rtv = { .tv_sec = 5, .tv_usec = 0 };
        struct timeval stv = { .tv_sec = 5, .tv_usec = 0 };
        lwip_setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));
        lwip_setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
        lwip_setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

        session(fd);
        finish(fd);
    }
}

void httpd_init(void)
{
    BaseType_t created = xTaskCreate(httpd_thread, "httpd", HTTPD_STACK_WORDS, NULL,
                configMAX_PRIORITIES - 3, NULL);
    if (created != pdPASS)
      debugf("HTTP: failed to create server task");
}
