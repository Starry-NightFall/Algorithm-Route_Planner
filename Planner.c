/*
 * ============================================================================
 *   ROUTE PLANNER  -  Algorithm Lab Project  (single-file C program, TUI)
 * ============================================================================
 *
 *   Build (Windows, MinGW) :  gcc route_planner.c -o route_planner.exe -O2
 *   Build (Linux / macOS)  :  gcc route_planner.c -o route_planner -O2 -lm
 *   Run                    :  route_planner      (a terminal of 80x30 or more)
 *
 *   The city is modelled as a weighted, undirected graph:
 *       vertex = location      edge = road (distance km, time min, fare Tk)
 *
 *   Syllabus topic                      Where it is used
 *   ----------------------------------  -------------------------------------
 *   Functions & Recursion               everywhere; path building, DFS, merge /
 *                                       quick sort, union-find, topo-sort (DFS)
 *   Linear / Binary Search              place picker, Find a Location
 *   Bubble/Selection/Insertion/         location & road listings, Kruskal edge
 *   Merge/Quick Sort                    sort, route ranking, sorting benchmark
 *   0/1 Knapsack, Fractional Knapsack   Budget Tour Planner
 *   Coin Change (DP, 0/1 knapsack)      Fare & Payment
 *   LCS                                 "did you mean?", route comparison
 *   LIS / LDS / LNDS / LNIS             elevation profile of a route
 *   BFS                                 fewest-stops route, Kahn topo sort
 *   DFS                                 all routes, connectivity, cycle finding
 *   Topological Sort                    Errand Planner
 *   Prim / Kruskal                      Minimum Road Network
 *   Dijkstra                            Shortest route; also draws the map
 *
 *   CONTENTS
 *    1. Configuration & global state       14. Feature: City Map & Traffic
 *    2. Colour theme & terminal layer      15. Feature: Shortest Route
 *    3. UI primitives                      16. Feature: Fewest Stops
 *    4. Input helpers                      17. Feature: All Possible Routes
 *    5. Menu widget & result views         18. Feature: Connectivity Check
 *    6. Graph core & map files             19. Feature: Minimum Road Network
 *    7. Sorting                            20. Feature: Errand Planner
 *    8. Searching                          21. Feature: Budget Tour Planner
 *    9. Place picker                       22. Feature: Fare & Payment
 *   10. Graph algorithms                   23. Feature: Route Analysis
 *   11. Route display                      24. Map Manager
 *   12. City map: layout & road routing    25. Sorting Benchmark
 *   13. City map: drawing                  26. Help, splash & main menu
 * ============================================================================
 */
#define _CRT_SECURE_NO_WARNINGS
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <stdarg.h>
#include <time.h>
#include <signal.h>
#include <math.h>

#ifdef _WIN32
  #include <windows.h>
  #include <conio.h>
  #include <io.h>
  #ifndef ENABLE_VIRTUAL_TERMINAL_PROCESSING
    #define ENABLE_VIRTUAL_TERMINAL_PROCESSING 0x0004
  #endif
#else
  #include <termios.h>
  #include <unistd.h>
  #include <sys/ioctl.h>
  #include <sys/select.h>
  #include <sys/time.h>
#endif

/* ============================================================================
 *  0. CENTRED OUTPUT
 *     Every byte the app prints goes through ui_write(). It puts g_margin
 *     spaces in front of each line, so all screens sit centred in a wide
 *     terminal without any drawing code having to know about it.
 *     A line starts after '\n', '\r' or a "cursor home" code; the margin is
 *     printed just before the line's first text or colour code (not before
 *     cursor / clear codes), so coloured bars never colour the margin.
 * ==========================================================================*/
static int g_margin = 0;          /* columns added to the left of every line */
static int g_at_bol = 1;          /* the cursor is at the start of a line    */

static void ui_write(const char *s) {
    while (*s) {
        const char *e = s + 1;
        int ctrl = 0;                                  /* cursor / clear code */
        if (*s == '\n' || *s == '\r') { fputc(*s, stdout); g_at_bol = 1; s++; continue; }
        if (*s == '\x1b') {                            /* one escape sequence */
            if (*e == '[') { e++; while (*e && !(*e >= '@' && *e <= '~')) e++; if (*e) e++; }
            else if (*e) e++;
            ctrl = e[-1] != 'm';
        }
        if (g_at_bol && !ctrl) {
            int i;
            for (i = 0; i < g_margin; i++) fputc(' ', stdout);
            g_at_bol = 0;
        }
        fwrite(s, 1, (size_t)(e - s), stdout);
        if (ctrl && e[-1] == 'H') g_at_bol = 1;          /* cursor went home */
        s = e;
    }
}
static int ui_vprintf(const char *fmt, va_list ap) {
    char small[8192], *buf = small;
    va_list ap2;
    int n;
    va_copy(ap2, ap);
    n = vsnprintf(small, sizeof small, fmt, ap);
    if (n >= (int)sizeof small && (buf = (char *)malloc((size_t)n + 1)) != NULL) vsnprintf(buf, (size_t)n + 1, fmt, ap2);
    else if (!buf) buf = small;
    va_end(ap2);
    ui_write(buf);
    if (buf != small) free(buf);
    return n;
}
static int ui_printf(const char *fmt, ...) {
    va_list ap;
    int n;
    va_start(ap, fmt); n = ui_vprintf(fmt, ap); va_end(ap);
    return n;
}
#define printf  ui_printf          /* from here on, all screen output is centred */
#define vprintf ui_vprintf

/* ============================================================================
 *  1. CONFIGURATION & GLOBAL STATE
 * ==========================================================================*/
#define MAX_LOC     60
#define MAX_ROAD    400
#define NAME_LEN    20            /* 19 visible characters + '\0'            */
#define NW          "19"          /* column width of a place name in tables  */
#define MAX_PATHS   3000          /* cap for "all possible routes"           */
#define INF         1e18
#define BOX_W       78            /* total width of a framed box             */
#define CW          (BOX_W - 4)   /* usable content width inside a box       */
#define SCREEN_H    30            /* rows every screen is designed to fit    */
#define DEFAULT_MAP "route_map.txt"
#define MAP_W       72            /* city map canvas width  (columns)        */
#define MAP_H       19            /* city map canvas height (rows)           */
#define ROUTE_MAX   1024          /* longest multi-leg route (errand day)    */
#define TOK_W       96            /* bytes for one coloured word in box_flow */

typedef struct { char name[NAME_LEN]; int elev, rating, visit, x, y; } Location;  /* x,y = map cell */
typedef struct { int u, v; double km; int min, fare, blocked, traffic; } Road;   /* traffic 0..3   */
typedef enum { M_DIST = 0, M_TIME = 1, M_FARE = 2, M_FREE = 3 } Metric;   /* M_FREE = time without traffic */

static Location L[MAX_LOC];  static int nL = 0;
static Road     R[MAX_ROAD]; static int nR = 0;
static int      adj[MAX_LOC][MAX_LOC];     /* road index between i and j, -1 */

static char g_map_name[48] = "Dhaka City (demo)";
static char g_map_path[128] = DEFAULT_MAP; /* file that Save writes to       */
static int  g_on_disk = 0;   /* the map was loaded from, or saved to, a file  */
static int  g_dirty = 0;     /* unsaved changes                              */
static int  g_trace = 0;     /* step-by-step algorithm trace                 */
static int  g_tty   = 1;     /* stdin is an interactive terminal             */
static int  g_last_from = -1, g_last_to = -1;   /* remembered by the picker  */

static const char *METRIC_NAME[] = { "Distance", "Time", "Fare", "Free-flow time" };
static const char *METRIC_OPTS[] = { "Distance", "Time", "Fare" };

/* breadcrumbs: one place to keep every screen's path in step with the menu */
#define CR_MAP       "Home › City Map"
#define CR_ROUTES    "Home › Routes"
#define CR_SHORTEST  CR_ROUTES " › Shortest Route"
#define CR_FEWEST    CR_ROUTES " › Fewest Stops"
#define CR_ALLROUTES CR_ROUTES " › All Possible Routes"
#define CR_NETWORK   "Home › Road Network"
#define CR_CONNECT   CR_NETWORK " › Connectivity Check"
#define CR_MST       CR_NETWORK " › Minimum Road Network"
#define CR_TRIP      "Home › Trip Planning"
#define CR_ERRANDS   CR_TRIP " › Errand Planner"
#define CR_TOUR      CR_TRIP " › Budget Tour Planner"
#define CR_FARE      CR_TRIP " › Fare & Payment"
#define CR_ANALYSIS  CR_TRIP " › Route Analysis"
#define CR_MANAGER   "Home › Tools › Map Manager"
#define CR_BENCH     "Home › Tools › Sorting Benchmark"
#define CR_HELP      "Home › Help & About"

/* ============================================================================
 *  2. COLOUR THEME & TERMINAL LAYER  (every colour the app uses is named here)
 * ==========================================================================*/
#define RST   "\x1b[0m"
#define BOLD  "\x1b[1m"
#define ITAL  "\x1b[3m"
#define RED   "\x1b[91m"
#define GRN   "\x1b[92m"
#define YEL   "\x1b[93m"
#define BLU   "\x1b[94m"
#define MAG   "\x1b[95m"
#define CYN   "\x1b[96m"
#define WHT   "\x1b[97m"
#define GRY   "\x1b[90m"
#define SOFT  "\x1b[37m"                            /* ordinary label text   */
#define ORG   "\x1b[38;5;214m"
#define BRD   "\x1b[38;5;67m"                       /* box borders           */
#define HDR   "\x1b[38;5;33m"                       /* header panel border   */
#define TTL   "\x1b[38;5;39m"                       /* header title, logo    */
#define LOGO2 "\x1b[38;5;45m"                       /* logo middle row       */
#define C_ROAD "\x1b[38;5;244m"                     /* map: clear road       */
#define C_FADE "\x1b[38;5;238m"                     /* map: road not in focus*/
#define C_SHUT "\x1b[38;5;88m"                      /* map: closed road      */
#define SELBG "\x1b[48;5;24m\x1b[97m\x1b[1m"        /* highlighted row/tab   */
#define BARBG "\x1b[48;5;236m\x1b[37m"              /* status bar            */
#define KEYBG "\x1b[48;5;239m\x1b[97m\x1b[1m"       /* key caps in hint bar  */
#define CHIPBG "\x1b[48;5;22m\x1b[97m\x1b[1m"       /* bank notes            */
#define MARKBG "\x1b[48;5;214m\x1b[30m\x1b[1m"      /* numbered map stops    */
#define CLS   "\x1b[2J\x1b[3J\x1b[H"
#define CUR_HOME "\x1b[H"
#define EOL   "\x1b[K"
#define EOS   "\x1b[J"
#define CUR_UP    "\x1b[%dA\r"                   /* printf: n lines up, column 1 */
#define CUR_RIGHT "\x1b[%dC"                     /* printf: n columns right      */
#define HIDE_CUR "\x1b[?25l"
#define SHOW_CUR "\x1b[?25h"

enum { K_NONE = 0, K_UP = 1000, K_DOWN, K_LEFT, K_RIGHT, K_ENTER, K_ESC,
       K_BACK, K_HOME, K_END, K_PGUP, K_PGDN, K_TAB };

#ifdef _WIN32
static DWORD g_old_mode; static UINT g_old_cp; static int g_mode_saved = 0;
#else
static struct termios g_old_tio; static int g_tio_raw = 0;
#endif

static void term_restore(void) {
    printf(RST SHOW_CUR);
    fflush(stdout);
#ifdef _WIN32
    if (g_mode_saved) {
        SetConsoleMode(GetStdHandle(STD_OUTPUT_HANDLE), g_old_mode);
        SetConsoleOutputCP(g_old_cp);
        g_mode_saved = 0;
    }
#else
    if (g_tio_raw) { tcsetattr(STDIN_FILENO, TCSANOW, &g_old_tio); g_tio_raw = 0; }
#endif
}

static void on_sigint(int sig) {
    (void)sig;
    printf("\n");
    term_restore();
    exit(130);
}

static void term_init(void) {
#ifdef _WIN32
    HANDLE h = GetStdHandle(STD_OUTPUT_HANDLE);
    DWORD mode;
    g_old_cp = GetConsoleOutputCP();
    if (GetConsoleMode(h, &mode)) {
        g_old_mode = mode; g_mode_saved = 1;
        SetConsoleMode(h, mode | ENABLE_PROCESSED_OUTPUT | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
    }
    SetConsoleOutputCP(CP_UTF8);
    g_tty = _isatty(_fileno(stdin));
#else
    g_tty = isatty(STDIN_FILENO);
#endif
    setvbuf(stdout, NULL, _IOFBF, 1 << 16);
    atexit(term_restore);
    signal(SIGINT, on_sigint);
}

/* terminal size; returns 0 (and 80×30) when output is not a terminal */
static int term_size(int *w, int *h) {
    *w = 80; *h = 30;
#ifdef _WIN32
    {
        CONSOLE_SCREEN_BUFFER_INFO csbi;
        if (GetConsoleScreenBufferInfo(GetStdHandle(STD_OUTPUT_HANDLE), &csbi)) {
            *w = csbi.srWindow.Right - csbi.srWindow.Left + 1;
            *h = csbi.srWindow.Bottom - csbi.srWindow.Top + 1;
            return 1;
        }
    }
#else
    {
        struct winsize ws;
        if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_col) { *w = ws.ws_col; *h = ws.ws_row; return 1; }
    }
#endif
    return 0;
}

/* re-centres the whole UI for the current terminal width */
static void update_margin(void) {
    int w, h;
    g_margin = (term_size(&w, &h) && w > BOX_W) ? (w - BOX_W) / 2 : 0;
}

static double now_ms(void) {
#ifdef _WIN32
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c);
    return (double)c.QuadPart * 1000.0 / (double)f.QuadPart;
#else
    struct timeval tv; gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000.0 + tv.tv_usec / 1000.0;
#endif
}

static void graceful_exit(void) {
    printf(RST SHOW_CUR "\n");
    term_restore();
    exit(0);
}

/* the names a scripted test may use for special keys (one per input line) */
static int key_word(const char *p) {
    static const struct { const char *w; int k; } W[] = {
        {"up", K_UP}, {"down", K_DOWN}, {"left", K_LEFT}, {"right", K_RIGHT},
        {"esc", K_ESC}, {"pgup", K_PGUP}, {"pgdn", K_PGDN}, {"tab", K_TAB}, {"bksp", K_BACK} };
    int i;
    for (i = 0; i < (int)(sizeof W / sizeof W[0]); i++)
        if (!strncmp(p, W[i].w, strlen(W[i].w)) && !isalnum((unsigned char)p[strlen(W[i].w)])) return W[i].k;
    return K_NONE;
}

/* Reads one key press. Arrow keys come back as K_UP / K_DOWN / ...
 * When stdin is not a terminal (scripted tests) one *line* is one key.     */
static int read_key(void) {
    fflush(stdout);
    if (!g_tty) {
        char line[128], *p;
        int k;
        if (!fgets(line, sizeof line, stdin)) graceful_exit();
        p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '\n' || *p == '\r' || *p == 0) return K_ENTER;
        if ((k = key_word(p)) != K_NONE) return k;
        return (unsigned char)*p;
    }
#ifdef _WIN32
    {
        int c = _getch();
        if (c == 0 || c == 224) {
            int d = _getch();
            switch (d) {
                case 72: return K_UP;    case 80: return K_DOWN;
                case 75: return K_LEFT;  case 77: return K_RIGHT;
                case 71: return K_HOME;  case 79: return K_END;
                case 73: return K_PGUP;  case 81: return K_PGDN;
            }
            return K_NONE;
        }
        if (c == '\r' || c == '\n') return K_ENTER;
        if (c == 27 || c == 3)      return K_ESC;
        if (c == 8)                 return K_BACK;
        if (c == 9)                 return K_TAB;
        return c;
    }
#else
    {
        struct termios raw;
        unsigned char c = 0;
        int res;
        tcgetattr(STDIN_FILENO, &g_old_tio);
        raw = g_old_tio;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 1; raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        g_tio_raw = 1;
        if (read(STDIN_FILENO, &c, 1) != 1) res = -1;
        else if (c == 27) {
            fd_set fs; struct timeval tv;
            res = K_ESC;
            FD_ZERO(&fs); FD_SET(STDIN_FILENO, &fs);
            tv.tv_sec = 0; tv.tv_usec = 40000;
            if (select(STDIN_FILENO + 1, &fs, NULL, NULL, &tv) > 0) {
                unsigned char s1 = 0, s2 = 0, s3 = 0;
                if (read(STDIN_FILENO, &s1, 1) == 1 && (s1 == '[' || s1 == 'O') &&
                    read(STDIN_FILENO, &s2, 1) == 1) {
                    switch (s2) {
                        case 'A': res = K_UP; break;    case 'B': res = K_DOWN; break;
                        case 'C': res = K_RIGHT; break; case 'D': res = K_LEFT; break;
                        case 'H': res = K_HOME; break;  case 'F': res = K_END; break;
                        default:
                            res = K_NONE;
                            if (s2 >= '1' && s2 <= '8' && read(STDIN_FILENO, &s3, 1) == 1 && s3 == '~') {
                                if (s2 == '1' || s2 == '7') res = K_HOME;
                                else if (s2 == '4' || s2 == '8') res = K_END;
                                else if (s2 == '5') res = K_PGUP;
                                else if (s2 == '6') res = K_PGDN;
                            }
                    }
                }
            }
        }
        else if (c == '\n' || c == '\r') res = K_ENTER;
        else if (c == 127 || c == 8)     res = K_BACK;
        else if (c == 9)                 res = K_TAB;
        else res = c;
        tcsetattr(STDIN_FILENO, TCSANOW, &g_old_tio);
        g_tio_raw = 0;
        if (res == -1) graceful_exit();
        return res;
    }
#endif
}

/* one key press with the cursor hidden */
static int wait_key(void) {
    int k;
    printf(HIDE_CUR);
    k = read_key();
    printf(SHOW_CUR);
    return k;
}
/* the same keys leave every screen: Esc, Backspace or Q */
static int is_back(int k) { return k == K_ESC || k == K_BACK || k == 'q' || k == 'Q'; }

/* ============================================================================
 *  3. UI PRIMITIVES  (boxes, bars, messages, text wrapping)
 * ==========================================================================*/

/* visible length of a string: skips ANSI escapes, counts UTF-8 code points */
static int vis_len(const char *s) {
    int n = 0;
    while (*s) {
        if (*s == '\x1b') {
            s++;
            if (*s == '[') { s++; while (*s && !(*s >= '@' && *s <= '~')) s++; if (*s) s++; }
            continue;
        }
        if (((unsigned char)*s & 0xC0) != 0x80) n++;
        s++;
    }
    return n;
}

static void rep(const char *s, int n) { while (n-- > 0) ui_write(s); }

/* strcat that can never overflow: when src does not fit it adds "…" once */
static void cat_bounded(char *dst, size_t size, const char *src) {
    size_t n = strlen(dst), m = strlen(src);
    if (n + m < size) { memcpy(dst + n, src, m + 1); return; }
    if (n + 4 <= size && !(n >= 3 && !strcmp(dst + n - 3, "…"))) strcpy(dst + n, "…");
}

/* cuts a coloured string to maxv visible characters, ending with "…" */
static void clip_vis(char *s, int maxv) {
    int v = 0;
    char *p = s;
    while (*p) {
        if (*p == '\x1b') {                               /* skip a colour code */
            p++;
            if (*p == '[') { p++; while (*p && !(*p >= '@' && *p <= '~')) p++; if (*p) p++; }
            continue;
        }
        if (((unsigned char)*p & 0xC0) != 0x80) {         /* first byte of a character */
            if (v == maxv - 1) { strcpy(p, "…" RST); return; }
            v++;
        }
        p++;
    }
}

/* copies at most maxv visible characters of plain text (UTF-8 aware) */
static void trunc_vis(char *dst, const char *src, int maxv) {
    strcpy(dst, src);
    if (vis_len(dst) > maxv) clip_vis(dst, maxv);
}

static void box_top(const char *title) {
    int used = 0;
    printf(BRD "╭");
    if (title && *title) {
        printf("─ " RST BOLD CYN "%s" RST BRD " ", title);
        used = 3 + vis_len(title);
    }
    rep("─", BOX_W - 2 - used);
    printf("╮" RST EOL "\n");
}
static void box_sep(void)    { printf(BRD "├"); rep("─", BOX_W - 2); printf("┤" RST EOL "\n"); }
static void box_bottom(void) { printf(BRD "╰"); rep("─", BOX_W - 2); printf("╯" RST EOL "\n"); }

static void framed_line(const char *frame, const char *text) {
    char buf[4096];
    int len;
    snprintf(buf, sizeof buf, "%s", text);
    len = vis_len(buf);
    if (len > CW) { clip_vis(buf, CW); len = CW; }       /* never break the frame */
    printf("%s│" RST " %s" RST, frame, buf);
    rep(" ", CW - len);
    printf(" %s│" RST EOL "\n", frame);
}
static void box_line(const char *fmt, ...) {
    char buf[4096];
    va_list ap;
    va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    framed_line(BRD, buf);
}

/* word-wrap plain text into lines of at most w characters */
static int wrap_text(const char *s, int w, char out[][160], int maxl) {
    int n = 0;
    while (*s && n < maxl) {
        int len = (int)strlen(s), cut;
        while (*s == ' ') { s++; len--; }
        if (len <= w) { strcpy(out[n++], s); break; }
        cut = w;
        while (cut > 0 && s[cut] != ' ') cut--;
        if (cut == 0) cut = w;
        memcpy(out[n], s, cut); out[n][cut] = 0; n++;
        s += cut;
    }
    return n;
}

/* lays out pre-coloured tokens joined by sep, wrapping inside the box     */
static void box_flow(char toks[][TOK_W], int n, const char *sep, int indent) {
    char line[4096];
    int lw = indent, i, sl = vis_len(sep);
    memset(line, ' ', indent); line[indent] = 0;
    for (i = 0; i < n; i++) {
        int tl = vis_len(toks[i]);
        int extra = (i < n - 1) ? sl : 0;
        if (lw + tl + extra > CW && lw > indent) {
            box_line("%s", line);
            memset(line, ' ', indent + 2); line[indent + 2] = 0; lw = indent + 2;
        }
        cat_bounded(line, sizeof line, toks[i]); lw += tl;
        if (i < n - 1) { cat_bounded(line, sizeof line, sep); lw += sl; }
    }
    if (lw > indent) box_line("%s", line);
}

static int count_blocked(void) { int i, c = 0; for (i = 0; i < nR; i++) c += R[i].blocked; return c; }

/* ---- header panel shown at the top of every screen ----
 *  ╭──────────────────────────────────────────────╮
 *  │      ◈  ROUTE PLANNER  ·  Algorithm Lab ...   │
 *  ├──────────────────────────────────────────────┤
 *  │  Date: 11-12-2026    Home › Map    Time: 18:01 │
 *  ╰──────────────────────────────────────────────╯                        */
#define PROJECT_TITLE "ROUTE PLANNER"
#define PROJECT_SUB   "Algorithm Lab Project  ·  Dhaka City Navigator"

static void top_bar(const char *crumb) {
    char date[32], clk[16], title[256], left[96], right[96], mid[256], line[512], cr[200];
    time_t now = time(NULL);
    struct tm *tmv = localtime(&now);
    int tl, ll, rl, space, ml, gap;
    strftime(date, sizeof date, "%d-%m-%Y", tmv);
    strftime(clk, sizeof clk, "%H:%M", tmv);

    printf(HDR "╭"); rep("─", BOX_W - 2); printf("╮" RST EOL "\n");
    snprintf(title, sizeof title, TTL BOLD "◈  " PROJECT_TITLE RST GRY "  ·  " PROJECT_SUB RST);
    tl = vis_len(title);
    snprintf(line, sizeof line, "%*s%s", (CW - tl) / 2, "", title);
    framed_line(HDR, line);
    printf(HDR "├"); rep("─", BOX_W - 2); printf("┤" RST EOL "\n");
    /* info row: date · where you are · time */
    snprintf(left, sizeof left, " " GRY "Date: " RST WHT "%s" RST, date);
    snprintf(right, sizeof right, "%s" GRY "Time: " RST WHT "%s" RST " ", g_trace ? YEL BOLD "● TRACE  " RST : "", clk);
    ll = vis_len(left); rl = vis_len(right);
    space = CW - ll - rl - 4;
    if (vis_len(crumb) > space) {               /* long path: keep only the page name */
        const char *p = crumb, *last = crumb;
        while ((p = strstr(p, "› ")) != NULL) { last = p + strlen("› "); p++; }
        snprintf(mid, sizeof mid, "… › %s", last);
        trunc_vis(cr, mid, space);
    } else trunc_vis(cr, crumb, space);
    snprintf(mid, sizeof mid, CYN "%s" RST, cr);
    ml = vis_len(mid);
    gap = (CW - ll - rl - ml) / 2;
    snprintf(line, sizeof line, "%s%*s%s%*s%s", left, gap, "", mid, CW - ll - rl - ml - gap, "", right);
    framed_line(HDR, line);
    printf(HDR "╰"); rep("─", BOX_W - 2); printf("╯" RST EOL "\n");
}

static void status_bar(void) {
    char buf[512], cl[64] = "", name[96], file[96], state[160];
    int b = count_blocked(), len;
    if (b) snprintf(cl, sizeof cl, RED " (%d closed)" RST BARBG, b);
    trunc_vis(name, g_map_name, 22);
    trunc_vis(file, g_map_path, 18);
    if (g_dirty)          snprintf(state, sizeof state, ORG "● unsaved changes" RST BARBG);
    else if (g_on_disk)   snprintf(state, sizeof state, GRN "✔ saved" RST BARBG GRY " %s" RST BARBG, file);
    else                  snprintf(state, sizeof state, GRY "○ built-in, not saved" RST BARBG);
    snprintf(buf, sizeof buf, " ▣ %s │ %d places │ %d roads%s │ %s", name, nL, nR, cl, state);
    len = vis_len(buf);
    printf(BARBG "%s", buf);
    rep(" ", BOX_W - len);
    printf(RST EOL);                   /* last line of the screen: no newline */
}

/* key hints:  hint_bar("↑↓","Move", "Enter","Select", NULL).  No newline at
 * the end, so a screen that is exactly SCREEN_H rows never scrolls.       */
static void hint_items(va_list ap, const char *first) {
    const char *k = first;
    while (k) {
        const char *label = va_arg(ap, const char *);
        printf(KEYBG " %s " RST GRY " %s  " RST, k, label);
        k = va_arg(ap, const char *);
    }
}
static void hint_bar(const char *first, ...) {
    va_list ap;
    printf(" ");
    va_start(ap, first); hint_items(ap, first); va_end(ap);
    printf(EOL);
}

static void screen(const char *crumb) { update_margin(); printf(CLS); top_bar(crumb); }

static void section(const char *title) { printf("\n  " CYN BOLD "▍%s" RST "\n", title); }

/* Algorithm badge + a one-line summary. The longer explanation is shown
 * only in Trace Mode, so ordinary screens stay short.                     */
static void intro(const char *algo, const char *summary, const char *details) {
    printf("  " SELBG " ⚙ %s " RST "  " GRY ITAL "%s" RST "\n", algo, summary);
    if (g_trace && details) {
        char lines[8][160];
        int n = wrap_text(details, BOX_W - 6, lines, 8), i;
        for (i = 0; i < n; i++) printf("  " GRY "%s" RST "\n", lines[i]);
    }
    printf("\n");
}

static void msg_ok(const char *fmt, ...)   { va_list ap; printf("  " GRN "✔ " RST); va_start(ap, fmt); vprintf(fmt,
        ap); va_end(ap); printf("\n"); }
static void msg_err(const char *fmt, ...)  { va_list ap; printf("  " RED "✖ " RST); va_start(ap, fmt); vprintf(fmt,
        ap); va_end(ap); printf("\n"); }
static void msg_warn(const char *fmt, ...) { va_list ap; printf("  " YEL "▲ " RST); va_start(ap, fmt); vprintf(fmt,
        ap); va_end(ap); printf("\n"); }
static void msg_info(const char *fmt, ...) { va_list ap; printf("  " CYN "» " RST); va_start(ap, fmt); vprintf(fmt,
        ap); va_end(ap); printf("\n"); }

/* trace lines are indented and dimmed so they read as "behind the scenes" */
static void tr(const char *fmt, ...) {
    va_list ap;
    printf("    " GRY "│ " RST);
    va_start(ap, fmt); vprintf(fmt, ap); va_end(ap);
    printf("\n");
}

/* "Enter Continue" footer; any key continues, the key is returned */
static int pause_key(const char *label) {
    int k;
    printf("\n");
    hint_bar("Enter", label ? label : "Continue", NULL);
    k = wait_key();
    printf("\n");
    return k;
}

/* "A Again · Esc Back" footer: 1 = again, 0 = back. Other keys are ignored,
 * so a stray key press never throws the user out of a result.             */
static int again_or_back(const char *again_label) {
    printf("\n");
    hint_bar("A", again_label, "Esc", "Back", NULL);
    for (;;) {
        int k = wait_key();
        if (k == 'a' || k == 'A') { printf("\n"); return 1; }
        if (is_back(k) || k == K_ENTER) { printf("\n"); return 0; }
    }
}

static void fmt_num(unsigned long long v, char *out) {
    char tmp[40];
    int n = 0, i, j = 0;
    do { if (n && n % 4 == 3) tmp[n++] = ','; tmp[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    for (i = n - 1; i >= 0; i--) out[j++] = tmp[i];
    out[j] = 0;
}

static void stars(int r, char *out) {    /* rating 0..10 as ★★★☆☆ */
    int i;
    strcpy(out, YEL);
    for (i = 0; i < 10; i++) { if (i == r) strcat(out, GRY); strcat(out, i < r ? "★" : "☆"); }
    strcat(out, RST);
}

static void bar(char *out, double frac, int width, const char *color) {
    int full = (int)(frac * width + 0.5), i;
    if (full > width) full = width;
    if (full < 0) full = 0;
    if (full == 0 && frac > 0.0001) full = 1;         /* keep tiny values visible */
    strcpy(out, color);
    for (i = 0; i < full; i++) strcat(out, "█");
    strcat(out, GRY);
    for (; i < width; i++) strcat(out, "░");
    strcat(out, RST);
}

/* ============================================================================
 *  4. INPUT HELPERS  (validated prompts)
 * ==========================================================================*/
static void trim(char *s) {
    int n = (int)strlen(s), i = 0;
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' || s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = 0;
    while (s[i] == ' ' || s[i] == '\t') i++;
    if (i) memmove(s, s + i, strlen(s + i) + 1);
}

static int read_line(const char *prompt, char *buf, int size) {
    printf(SHOW_CUR "  " CYN "›" RST " %s " WHT BOLD, prompt);
    fflush(stdout);
    if (!fgets(buf, size, stdin)) graceful_exit();
    g_at_bol = 1;                            /* the echoed Enter went to column 0 */
    printf(RST);
    if (!strchr(buf, '\n')) { int c; while ((c = getchar()) != '\n' && c != EOF) {} }
    trim(buf);
    if (!g_tty) printf("%s\n", buf);         /* echo scripted input */
    return (int)strlen(buf);
}

static int is_number(const char *s) {
    if (*s == '-' || *s == '+') s++;
    if (!*s) return 0;
    while (*s) { if (!isdigit((unsigned char)*s)) return 0; s++; }
    return 1;
}

/* returns 1 with *out set, 0 when the user cancels (empty input, no default) */
static int ask_int(const char *prompt, int lo, int hi, int has_def, int def, int *out) {
    char buf[64], p[256];
    if (has_def) snprintf(p, sizeof p, "%s " GRY "[%d]" RST ":", prompt, def);
    else         snprintf(p, sizeof p, "%s:", prompt);
    for (;;) {
        read_line(p, buf, sizeof buf);
        if (!buf[0]) { if (has_def) { *out = def; return 1; } return 0; }
        if (!is_number(buf)) { msg_err("Please enter a whole number."); continue; }
        {
            long v = strtol(buf, NULL, 10);
            if (v < lo || v > hi) { msg_err("Enter a value between %d and %d.", lo, hi); continue; }
            *out = (int)v;
            return 1;
        }
    }
}

static int ask_double(const char *prompt, double lo, double hi, int has_def, double def, double *out) {
    char buf[64], p[256], *end;
    if (has_def) snprintf(p, sizeof p, "%s " GRY "[%.1f]" RST ":", prompt, def);
    else         snprintf(p, sizeof p, "%s:", prompt);
    for (;;) {
        double v;
        read_line(p, buf, sizeof buf);
        if (!buf[0]) { if (has_def) { *out = def; return 1; } return 0; }
        v = strtod(buf, &end);
        if (*end) { msg_err("Please enter a number, e.g. 4.5"); continue; }
        if (v < lo || v > hi) { msg_err("Enter a value between %.1f and %.1f.", lo, hi); continue; }
        *out = v;
        return 1;
    }
}

static int ask_yesno(const char *prompt, int def) {
    int k;
    printf(SHOW_CUR "  " CYN "?" RST " %s " GRY "%s" RST " ", prompt, def ? "(Y/n)" : "(y/N)");
    for (;;) {
        k = read_key();
        if (k == K_ENTER) { printf("%s\n", def ? GRN "yes" RST : GRY "no" RST); return def; }
        if (k == 'y' || k == 'Y') { printf(GRN "yes" RST "\n"); return 1; }
        if (k == 'n' || k == 'N' || k == K_ESC) { printf(GRY "no" RST "\n"); return 0; }
    }
}

/* horizontal option picker:  Optimize by  [Distance]  Time  Fare
 * ←/→ or Tab moves, Enter confirms, first letter jumps, Esc cancels (-1)   */
static int choose_inline(const char *label, const char **opts, int n, int def) {
    int sel = def, i, k;
    printf(HIDE_CUR);
    for (;;) {
        printf("\r" EOL "  " CYN "›" RST " %s  ", label);
        for (i = 0; i < n; i++) {
            if (i == sel) printf(SELBG " %s " RST " ", opts[i]);
            else          printf(GRY " %s " RST " ", opts[i]);
        }
        printf(GRY "  ←/→ · Enter" RST);
        k = read_key();
        if (k == K_LEFT)                 sel = (sel + n - 1) % n;
        else if (k == K_RIGHT || k == K_TAB) sel = (sel + 1) % n;
        else if (k == K_ENTER) break;
        else if (k == K_ESC) { printf(SHOW_CUR "\n"); return -1; }
        else if (k < 256 && isalnum(k)) {
            for (i = 0; i < n; i++)
                if (tolower((unsigned char)opts[i][0]) == tolower(k)) { sel = i; break; }
            if (i < n) break;
            if (isdigit(k) && k - '1' >= 0 && k - '1' < n) { sel = k - '1'; break; }
        }
        if (!g_tty) printf("\n");
    }
    printf("\r" EOL "  " CYN "›" RST " %s  " SELBG " %s " RST SHOW_CUR "\n", label, opts[sel]);
    return sel;
}

/* ============================================================================
 *  5. MENU WIDGET & RESULT VIEWS
 * ==========================================================================*/
typedef struct { char key; const char *label; const char *tag; const char *desc; } MenuItem;

static int run_menu(const char *crumb, const char *title, const MenuItem *it, int n, int *selp) {
    int s = selp ? *selp : 0, first = 1, i, k;
    while (s < n && !it[s].key) s++;
    if (s >= n) s = 0;
    printf(HIDE_CUR);
    for (;;) {
        char d[2][160];
        int dn;
        update_margin();                       /* follows a resized window */
        printf("%s", first ? CLS : CUR_HOME);
        first = 0;
        top_bar(crumb);
        box_top(title);
        for (i = 0; i < n; i++) {
            char left[160], keyc;
            const char *tag;
            int pad;
            if (!it[i].key) { box_line(GRY BOLD "  %s" RST, it[i].label); continue; }
            keyc = (char)toupper((unsigned char)it[i].key);
            tag = it[i].tag ? it[i].tag : "";
            if (i == s) {
                snprintf(left, sizeof left, " ▶ [%c]  %s", keyc, it[i].label);
                pad = CW - vis_len(left) - vis_len(tag) - 1;
                box_line(SELBG "%s%*s%s " RST, left, pad, "", tag);
            } else {
                snprintf(left, sizeof left, "   " CYN "[%c]" RST "  %s", keyc, it[i].label);
                pad = CW - vis_len(left) - vis_len(tag) - 1;
                box_line("%s%*s" GRY "%s " RST, left, pad, "", tag);
            }
        }
        box_bottom();
        dn = wrap_text(it[s].desc ? it[s].desc : "", BOX_W - 7, d, 2);
        printf("  " CYN "»" RST " " ITAL GRY "%s%s" RST EOL "\n", dn ? d[0] : "", dn > 1 ? "…" : "");
        hint_bar("↑↓", "Move", "Enter", "Select", "Key", "Jump", "Esc", "Back", NULL);
        printf("\n");
        status_bar();
        printf(EOS);
        k = read_key();
        if (k == K_UP)   { do { s = (s + n - 1) % n; } while (!it[s].key); }
        else if (k == K_DOWN || k == K_TAB) { do { s = (s + 1) % n; } while (!it[s].key); }
        else if (k == K_HOME) { s = 0; while (!it[s].key) s++; }
        else if (k == K_END)  { s = n - 1; while (!it[s].key) s--; }
        else if (k == K_ENTER) { if (selp) *selp = s; printf(SHOW_CUR); return s; }
        else if (k == K_ESC || k == K_BACK) { printf(SHOW_CUR); return -1; }
        else if (k > 0 && k < 256) {
            for (i = 0; i < n; i++)
                if (it[i].key && tolower((unsigned char)it[i].key) == tolower(k)) {
                    if (selp) *selp = i;
                    printf(SHOW_CUR);
                    return i;
                }
        }
    }
}

/* A result made of several views (e.g. Map / Details), each of which may
 * have several pages. ←/→ switches view, ↑/↓ turns pages, A = do it again,
 * Esc / Enter = back. A view draws one page and returns its page count.    */
typedef int (*ViewFn)(void *ctx, int page);
typedef struct { const char *name; ViewFn fn; } View;

static int show_views(const char *crumb, const View *v, int n, void *ctx, const char *again_label) {
    int cur = 0, page = 0;
    for (;;) {
        int pages, k, i;
        char pg[32];
        screen(crumb);
        pages = v[cur].fn(ctx, page);
        if (pages < 1) pages = 1;
        printf("\n ");
        for (i = 0; n > 1 && i < n; i++)
            printf("%s %s " RST " ", i == cur ? SELBG : GRY, v[i].name);
        snprintf(pg, sizeof pg, "Page %d/%d", page + 1, pages);
        if (n > 1)        printf(KEYBG " ←→ " RST GRY " View  " RST);
        if (pages > 1)    printf(KEYBG " ↑↓ " RST GRY " %s  " RST, pg);
        if (again_label)  printf(KEYBG " A " RST GRY " %s  " RST, again_label);
        printf(KEYBG " Esc " RST GRY " Back" RST EOL);
        k = wait_key();
        if (n > 1 && (k == K_RIGHT || k == K_TAB || k == 'm' || k == 'M')) { cur = (cur + 1) % n; page = 0; }
        else if (n > 1 && k == K_LEFT) { cur = (cur + n - 1) % n; page = 0; }
        else if ((k == K_DOWN || k == K_PGDN || k == ' ') && page < pages - 1) page++;
        else if ((k == K_UP || k == K_PGUP) && page > 0) page--;
        else if (again_label && (k == 'a' || k == 'A')) return 1;
        else if (is_back(k) || k == K_ENTER) return 0;
    }
}

/* page helper for long tables: rows [*from, *to) of page p, returns pages */
static int page_rows(int n, int per, int p, int *from, int *to) {
    int pages = n ? (n + per - 1) / per : 1;
    if (p >= pages) p = pages - 1;
    *from = p * per;
    *to = *from + per < n ? *from + per : n;
    return pages;
}

/* ============================================================================
 *  6. GRAPH CORE  (demo map, adjacency matrix, map files)
 * ==========================================================================*/
/*  name, elevation, tourist rating, visit minutes, map column, map row
 *  (positions follow the real north-south / east-west layout of Dhaka)      */
static const struct { const char *name; int elev, rating, visit, x, y; } DEMO_LOC[] = {
    {"Airport", 8, 0, 0, 56, 3},          {"Uttara", 12, 0, 0, 40, 0},
    {"Mirpur 10", 14, 0, 0, 10, 3},       {"National Zoo", 18, 7, 120, 2, 0},
    {"Mohakhali", 11, 0, 0, 32, 6},       {"Banani", 13, 0, 0, 50, 6},
    {"Gulshan Lake", 9, 5, 40, 56, 9},    {"Hatirjheel", 6, 7, 45, 40, 9},
    {"Farmgate", 15, 0, 0, 18, 9},        {"Dhanmondi Lake", 10, 6, 40, 4, 12},
    {"Shahbag Museum", 12, 8, 90, 24, 12}, {"New Market", 9, 4, 60, 4, 15},
    {"Shahid Minar", 11, 8, 30, 24, 15},  {"Motijheel", 7, 0, 0, 48, 12},
    {"Lalbagh Fort", 8, 9, 75, 8, 18},    {"Ahsan Manzil", 5, 9, 60, 30, 18},
    {"Sadarghat", 3, 6, 45, 48, 18},      {"Badda", 10, 0, 0, 64, 6},
    {"Kamalapur", 6, 0, 0, 58, 15}
};
/* traffic jams present when the demo map starts: from, to, level (1..3)    */
static const int DEMO_TRAFFIC[][3] = {
    {4, 8, 3}, {13, 15, 3}, {8, 10, 2}, {2, 8, 2}, {0, 5, 2},
    {5, 6, 1}, {10, 13, 1}, {7, 8, 1}
};
static const struct { int u, v; double km; int min, fare; } DEMO_ROAD[] = {
    {0, 1, 5.0, 15, 30},  {0, 5, 8.0, 25, 50},   {0, 4, 10.0, 18, 80},  {1, 2, 9.0, 30, 50},
    {1, 17, 11.0, 35, 60}, {2, 3, 3.0, 10, 20},  {2, 8, 7.5, 30, 30},   {2, 4, 6.0, 25, 35},
    {2, 10, 9.0, 20, 60}, {4, 5, 2.0, 8, 15},    {4, 8, 4.0, 15, 20},   {5, 6, 2.5, 10, 20},
    {6, 17, 3.0, 12, 20}, {6, 7, 3.5, 12, 25},   {7, 8, 3.0, 12, 20},   {7, 13, 4.5, 18, 30},
    {17, 7, 3.0, 10, 20}, {8, 9, 3.5, 15, 20},   {8, 10, 2.5, 10, 15},  {9, 11, 2.0, 8, 15},
    {9, 10, 3.0, 12, 20}, {10, 12, 1.5, 6, 10},  {10, 13, 3.0, 14, 20}, {11, 14, 2.5, 12, 15},
    {12, 14, 2.5, 12, 20}, {12, 15, 3.0, 15, 20}, {13, 18, 1.5, 6, 10},  {13, 15, 3.0, 15, 20},
    {15, 16, 1.0, 5, 10}, {14, 15, 2.5, 12, 15}, {18, 16, 3.5, 15, 20}
};
#define COUNT(a) ((int)(sizeof(a) / sizeof((a)[0])))

static void rebuild_adj(void) {
    int i, j;
    for (i = 0; i < MAX_LOC; i++) for (j = 0; j < MAX_LOC; j++) adj[i][j] = -1;
    for (i = 0; i < nR; i++) { adj[R[i].u][R[i].v] = i; adj[R[i].v][R[i].u] = i; }
}

/* ---- traffic: each level multiplies a road's travel time ---- */
static const double TRAFFIC_FACTOR[] = { 1.0, 1.5, 2.0, 3.0 };
static const char  *TRAFFIC_NAME[]   = { "clear", "slow", "heavy", "jam" };
static const char  *TRAFFIC_COL[]    = { GRN, YEL, ORG, RED };
static const char  *TRAFFIC_BOLD[]   = { CYN BOLD, YEL BOLD, ORG BOLD, RED BOLD };

static int usable(int r) { return r >= 0 && !R[r].blocked; }
static int road_time(int r) { return (int)(R[r].min * TRAFFIC_FACTOR[R[r].traffic] + 0.5); }
static double road_w(int r, int m) {
    switch (m) {
        case M_DIST: return R[r].km;
        case M_TIME: return (double)road_time(r);      /* live time, with traffic */
        case M_FREE: return (double)R[r].min;          /* free-flow time          */
        default:     return (double)R[r].fare;
    }
}
static int degree(int u) { int v, c = 0; for (v = 0; v < nL; v++) if (adj[u][v] >= 0) c++; return c; }
static void fmt_metric(double v, int m, char *out) {
    if (m == M_DIST) sprintf(out, "%.1f km", v);
    else if (m == M_TIME || m == M_FREE) sprintf(out, "%.0f min", v);
    else sprintf(out, "Tk %.0f", v);
}

static void forget_places(void) { g_last_from = g_last_to = -1; }   /* IDs changed */

static void load_demo(void) {
    int i;
    nL = COUNT(DEMO_LOC);
    nR = COUNT(DEMO_ROAD);
    for (i = 0; i < nL; i++) {
        strcpy(L[i].name, DEMO_LOC[i].name);
        L[i].elev = DEMO_LOC[i].elev; L[i].rating = DEMO_LOC[i].rating; L[i].visit = DEMO_LOC[i].visit;
        L[i].x = DEMO_LOC[i].x; L[i].y = DEMO_LOC[i].y;
    }
    for (i = 0; i < nR; i++) {
        R[i].u = DEMO_ROAD[i].u; R[i].v = DEMO_ROAD[i].v; R[i].km = DEMO_ROAD[i].km;
        R[i].min = DEMO_ROAD[i].min; R[i].fare = DEMO_ROAD[i].fare; R[i].blocked = 0; R[i].traffic = 0;
    }
    strcpy(g_map_name, "Dhaka City (demo)");
    rebuild_adj();
    for (i = 0; i < COUNT(DEMO_TRAFFIC); i++) {
        int r = adj[DEMO_TRAFFIC[i][0]][DEMO_TRAFFIC[i][1]];
        if (r >= 0) R[r].traffic = DEMO_TRAFFIC[i][2];
    }
    forget_places();
    g_dirty = 0;
    g_on_disk = 0;
}

static void swap_chars(char *s, char from, char to) { for (; *s; s++) if (*s == from) *s = to; }
static int ci_cmp(const char *a, const char *b);

/* A place needs its own map cell with a free cell all around it: roads
 * leave through those neighbours. Returns the place in the way, or -1.     */
static int spot_taken_in(const Location *P, int n, int x, int y, int except) {
    int i;
    for (i = 0; i < n; i++)
        if (i != except && abs(P[i].x - x) <= 1 && abs(P[i].y - y) <= 1) return i;
    return -1;
}
static int spot_taken(int x, int y, int except) { return spot_taken_in(L, nL, x, y, except); }

/* moves place i to the nearest free spot (searching outward ring by ring) */
static int nudge_place(Location *P, int n, int i) {
    int r, dx, dy;
    if (spot_taken_in(P, n, P[i].x, P[i].y, i) < 0) return 0;
    for (r = 1; r < MAP_W; r++)
        for (dy = -r; dy <= r; dy++)
            for (dx = -r; dx <= r; dx++) {
                int x = P[i].x + dx, y = P[i].y + dy;
                if ((abs(dx) != r && abs(dy) != r) || x < 0 || y < 0 || x >= MAP_W || y >= MAP_H) continue;
                if (spot_taken_in(P, n, x, y, i) < 0) { P[i].x = x; P[i].y = y; return 1; }
            }
    return 0;
}

static int save_map(const char *path) {
    FILE *f = fopen(path, "w");
    char buf[64];
    int i;
    if (!f) return 0;
    fprintf(f, "# Route Planner map file  (use '_' instead of spaces in names)\n");
    strcpy(buf, g_map_name); swap_chars(buf, ' ', '_');
    fprintf(f, "NAME %s\nVERSION 2\n\n", buf);
    fprintf(f, "# name  elevation_m  tourist_rating(0-10)  visit_minutes  map_column(0-%d)  map_row(0-%d)\nLOCATIONS %d\n",
            MAP_W - 1, MAP_H - 1, nL);
    for (i = 0; i < nL; i++) {
        strcpy(buf, L[i].name); swap_chars(buf, ' ', '_');
        fprintf(f, "%-20s %5d %3d %4d %4d %3d\n", buf, L[i].elev, L[i].rating, L[i].visit, L[i].x, L[i].y);
    }
    fprintf(f, "\n# from_id  to_id  distance_km  free_flow_min  fare_tk  closed(0/1)  traffic(0=clear 1=slow 2=heavy 3=jam)\nROADS %d\n", nR);
    for (i = 0; i < nR; i++)
        fprintf(f, "%3d %3d %7.2f %5d %5d %d %d\n", R[i].u, R[i].v, R[i].km, R[i].min, R[i].fare, R[i].blocked,
                R[i].traffic);
    fclose(f);
    return 1;
}

/* reads the next whitespace separated token, skipping '#' comments */
static int next_tok(FILE *f, char *buf, int size) {
    int c, n = 0;
    for (;;) {
        c = fgetc(f);
        if (c == EOF) return 0;
        if (c == '#') { while (c != '\n' && c != EOF) c = fgetc(f); continue; }
        if (!isspace(c)) break;
    }
    while (c != EOF && !isspace(c)) { if (n < size - 1) buf[n++] = (char)c; c = fgetc(f); }
    buf[n] = 0;
    return 1;
}

/* Loads into temporary arrays first, so a bad file never damages the map. */
static int load_map(const char *path, char *err) {
    static Location tL[MAX_LOC];
    static Road tR[MAX_ROAD];
    char tok[64], name[48] = "Custom map";
    int tn, tm, i, j, ver = 1, moved = 0;
    FILE *f = fopen(path, "r");
    if (!f) { strcpy(err, "file not found"); return 0; }
#define BAD(msg) do { strcpy(err, msg); fclose(f); return 0; } while (0)
    if (!next_tok(f, tok, sizeof tok)) BAD("file is empty");
    if (!strcmp(tok, "NAME")) {
        if (!next_tok(f, name, sizeof name)) BAD("missing map name");
        swap_chars(name, '_', ' ');
        if (!next_tok(f, tok, sizeof tok)) BAD("missing LOCATIONS section");
    }
    if (!strcmp(tok, "VERSION")) {
        if (!next_tok(f, tok, sizeof tok)) BAD("missing version number");
        ver = atoi(tok);
        if (!next_tok(f, tok, sizeof tok)) BAD("missing LOCATIONS section");
    }
    if (strcmp(tok, "LOCATIONS") || !next_tok(f, tok, sizeof tok)) BAD("missing LOCATIONS section");
    tn = atoi(tok);
    if (tn < 1 || tn > MAX_LOC) BAD("location count out of range");
    for (i = 0; i < tn; i++) {
        char e[16], r[16], v[16];
        if (!next_tok(f, tok, sizeof tok) || !next_tok(f, e, 16) || !next_tok(f, r, 16) || !next_tok(f, v, 16))
            BAD("location list is incomplete");
        if (strlen(tok) >= NAME_LEN) tok[NAME_LEN - 1] = 0;
        swap_chars(tok, '_', ' ');
        strcpy(tL[i].name, tok);
        tL[i].elev = atoi(e); tL[i].rating = atoi(r); tL[i].visit = atoi(v);
        if (ver >= 2) {
            char xs[16], ys[16];
            if (!next_tok(f, xs, 16) || !next_tok(f, ys, 16)) BAD("location map position is missing");
            tL[i].x = atoi(xs); tL[i].y = atoi(ys);
        } else {                                   /* old files: place on a ring */
            double a = 6.2831853 * i / tn;
            tL[i].x = 34 + (int)(30 * cos(a)); tL[i].y = 9 + (int)(8 * sin(a));
        }
        if (tL[i].x < 0) tL[i].x = 0;
        if (tL[i].x >= MAP_W) tL[i].x = MAP_W - 1;
        if (tL[i].y < 0) tL[i].y = 0;
        if (tL[i].y >= MAP_H) tL[i].y = MAP_H - 1;
        if (tL[i].rating < 0 || tL[i].rating > 10) BAD("rating must be 0-10");
        for (j = 0; j < i; j++)
            if (!ci_cmp(tL[j].name, tL[i].name)) BAD("two locations have the same name");
    }
    for (i = 0; i < tn; i++) moved += nudge_place(tL, tn, i);   /* no two places on one spot */
    if (!next_tok(f, tok, sizeof tok) || strcmp(tok, "ROADS") || !next_tok(f, tok, sizeof tok))
        BAD("missing ROADS section");
    tm = atoi(tok);
    if (tm < 0 || tm > MAX_ROAD) BAD("road count out of range");
    for (i = 0; i < tm; i++) {
        char a[16], b[16], k[16], mi[16], fa[16], bl[16];
        if (!next_tok(f, a, 16) || !next_tok(f, b, 16) || !next_tok(f, k, 16) ||
            !next_tok(f, mi, 16) || !next_tok(f, fa, 16) || !next_tok(f, bl, 16))
            BAD("road list is incomplete");
        tR[i].u = atoi(a); tR[i].v = atoi(b); tR[i].km = atof(k);
        tR[i].min = atoi(mi); tR[i].fare = atoi(fa); tR[i].blocked = atoi(bl) ? 1 : 0; tR[i].traffic = 0;
        if (ver >= 2) {
            char tf[16];
            if (!next_tok(f, tf, 16)) BAD("road traffic level is missing");
            tR[i].traffic = atoi(tf);
            if (tR[i].traffic < 0 || tR[i].traffic > 3) BAD("traffic level must be 0-3");
        }
        if (tR[i].u < 0 || tR[i].u >= tn || tR[i].v < 0 || tR[i].v >= tn || tR[i].u == tR[i].v)
            BAD("a road refers to an invalid location");
        if (tR[i].km <= 0 || tR[i].min < 0 || tR[i].fare < 0) BAD("a road has invalid values");
        for (j = 0; j < i; j++)
            if ((tR[j].u == tR[i].u && tR[j].v == tR[i].v) || (tR[j].u == tR[i].v && tR[j].v == tR[i].u))
                BAD("the same road is listed twice");
    }
#undef BAD
    fclose(f);
    nL = tn; nR = tm;
    memcpy(L, tL, sizeof(Location) * tn);
    memcpy(R, tR, sizeof(Road) * tm);
    strcpy(g_map_name, name);
    snprintf(g_map_path, sizeof g_map_path, "%s", path);
    rebuild_adj();
    forget_places();
    g_on_disk = 1;
    g_dirty = moved > 0;                 /* positions were fixed: offer to save */
    return 1;
}

/* ============================================================================
 *  7. SORTING  (5 algorithms over an index array + comparison counters)
 *     Every sort works on int indices and a comparator, so the same code
 *     sorts locations, roads, routes, tourist spots and benchmark data.
 * ==========================================================================*/
typedef int (*CmpFn)(int, int);
typedef enum { S_BUBBLE, S_SELECTION, S_INSERTION, S_MERGE, S_QUICK, S_COUNT } SortAlg;
static const char *SORT_OPTS[] = { "Bubble", "Selection", "Insertion", "Merge", "Quick" };
static const char *SORT_BIGO[] = { "O(n²)", "O(n²)", "O(n²)", "O(n log n)", "O(n log n)" };

static CmpFn g_cmp_fn;                       /* comparator of the running sort */
static unsigned long long g_comparisons, g_moves;
static int *g_tmp;                           /* merge sort buffer             */

static int CMP(int a, int b) { g_comparisons++; return g_cmp_fn(a, b); }
static void SWAP(int *x, int *y) { int t = *x; *x = *y; *y = t; g_moves++; }

static void bubble_sort(int *a, int n) {
    int i, j, swapped;
    for (i = 0; i < n - 1; i++) {
        swapped = 0;
        for (j = 0; j < n - 1 - i; j++)
            if (CMP(a[j], a[j + 1]) > 0) { SWAP(&a[j], &a[j + 1]); swapped = 1; }
        if (!swapped) break;                 /* already sorted -> stop early */
    }
}
static void selection_sort(int *a, int n) {
    int i, j, m;
    for (i = 0; i < n - 1; i++) {
        m = i;
        for (j = i + 1; j < n; j++) if (CMP(a[j], a[m]) < 0) m = j;
        if (m != i) SWAP(&a[i], &a[m]);
    }
}
static void insertion_sort(int *a, int n) {
    int i, j, key;
    for (i = 1; i < n; i++) {
        key = a[i];
        for (j = i - 1; j >= 0 && CMP(a[j], key) > 0; j--) { a[j + 1] = a[j]; g_moves++; }
        a[j + 1] = key;
    }
}
static void merge_rec(int *a, int l, int r) {            /* recursive */
    int m, i, j, k;
    if (l >= r) return;
    m = (l + r) / 2;
    merge_rec(a, l, m);
    merge_rec(a, m + 1, r);
    i = l; j = m + 1; k = l;
    while (i <= m && j <= r) g_tmp[k++] = (CMP(a[i], a[j]) <= 0) ? a[i++] : a[j++];
    while (i <= m) g_tmp[k++] = a[i++];
    while (j <= r) g_tmp[k++] = a[j++];
    for (k = l; k <= r; k++) { a[k] = g_tmp[k]; g_moves++; }
}
static void merge_sort(int *a, int n) {
    if (n < 2) return;
    g_tmp = (int *)malloc(sizeof(int) * n);
    if (!g_tmp) return;
    merge_rec(a, 0, n - 1);
    free(g_tmp);
}
static void quick_rec(int *a, int lo, int hi) {          /* recursive */
    while (lo < hi) {
        int mid = lo + (hi - lo) / 2, p, i = lo, j;
        SWAP(&a[mid], &a[hi]);                 /* middle element as pivot */
        p = a[hi];
        for (j = lo; j < hi; j++)
            if (CMP(a[j], p) < 0) { if (i != j) SWAP(&a[i], &a[j]); i++; }
        SWAP(&a[i], &a[hi]);
        /* recurse on the smaller half, loop on the larger: bounded depth */
        if (i - lo < hi - i) { quick_rec(a, lo, i - 1); lo = i + 1; }
        else                 { quick_rec(a, i + 1, hi); hi = i - 1; }
    }
}
static void quick_sort(int *a, int n) { if (n > 1) quick_rec(a, 0, n - 1); }

static void sort_idx(int *a, int n, CmpFn f, int alg) {
    g_cmp_fn = f; g_comparisons = 0; g_moves = 0;
    switch (alg) {
        case S_BUBBLE:    bubble_sort(a, n); break;
        case S_SELECTION: selection_sort(a, n); break;
        case S_INSERTION: insertion_sort(a, n); break;
        case S_MERGE:     merge_sort(a, n); break;
        default:          quick_sort(a, n); break;
    }
}

/* ---- comparators (they receive indices, so they read the global arrays) ---- */
static int ci_cmp(const char *a, const char *b) {
    while (*a && *b) {
        int d = tolower((unsigned char)*a) - tolower((unsigned char)*b);
        if (d) return d;
        a++; b++;
    }
    return tolower((unsigned char)*a) - tolower((unsigned char)*b);
}
static int g_sort_metric = M_DIST;            /* used by cmp_road            */
static int cmp_loc_name(int a, int b)   { return ci_cmp(L[a].name, L[b].name); }
static int cmp_loc_elev(int a, int b)   { return L[a].elev - L[b].elev; }
static int cmp_loc_deg(int a, int b)    { return degree(b) - degree(a); }
static int cmp_loc_rating(int a, int b) { return L[b].rating != L[a].rating ? L[b].rating - L[a].rating : a - b; }
static int cmp_road(int a, int b) {
    double d = road_w(a, g_sort_metric) - road_w(b, g_sort_metric);
    return d < 0 ? -1 : d > 0 ? 1 : a - b;
}

/* ============================================================================
 *  8. SEARCHING  (binary search, linear search, LCS similarity)
 * ==========================================================================*/
static int ci_starts(const char *h, const char *n) {
    for (; *n; h++, n++) if (tolower((unsigned char)*h) != tolower((unsigned char)*n)) return 0;
    return 1;
}
static int ci_contains(const char *h, const char *n) {
    size_t ln = strlen(n), i;
    if (!ln) return 1;
    for (; *h; h++) {
        for (i = 0; i < ln && h[i] && tolower((unsigned char)h[i]) == tolower((unsigned char)n[i]); i++) {}
        if (i == ln) return 1;
    }
    return 0;
}

/* Binary search for an exact (case-insensitive) name. The names are first
 * sorted alphabetically with Merge Sort, then the range is halved.          */
static int find_exact(const char *q, int trace) {
    int idx[MAX_LOC], i, lo = 0, hi = nL - 1, step = 0;
    for (i = 0; i < nL; i++) idx[i] = i;
    sort_idx(idx, nL, cmp_loc_name, S_MERGE);
    if (trace) tr(BOLD "Binary search" RST " for \"%s\" in %d names (sorted by Merge Sort)", q, nL);
    while (lo <= hi) {
        int mid = (lo + hi) / 2, c = ci_cmp(q, L[idx[mid]].name);
        step++;
        if (trace) tr("step %d  lo=%-2d mid=%-2d hi=%-2d  \"%s\" → %s", step, lo, mid, hi, L[idx[mid]].name,
                      c == 0 ? GRN "found!" RST : c < 0 ? "go left" : "go right");
        if (c == 0) return idx[mid];
        if (c < 0) hi = mid - 1; else lo = mid + 1;
    }
    if (trace) tr("not found after %d steps", step);
    return -1;
}

/* Longest Common Subsequence of two strings (case-insensitive) - DP table */
static int lcs_str(const char *a, const char *b) {
    static int dp[64][64];
    int n = (int)strlen(a), m = (int)strlen(b), i, j;
    if (n > 63) n = 63;
    if (m > 63) m = 63;
    for (i = 0; i <= n; i++)
        for (j = 0; j <= m; j++) {
            if (!i || !j) dp[i][j] = 0;
            else if (tolower((unsigned char)a[i - 1]) == tolower((unsigned char)b[j - 1])) dp[i][j] = dp[i - 1][j - 1] + 1;
            else dp[i][j] = dp[i - 1][j] > dp[i][j - 1] ? dp[i - 1][j] : dp[i][j - 1];
        }
    return dp[n][m];
}
/* similarity 0..1: shared letters in order, relative to both lengths */
static double name_similarity(const char *q, const char *name) {
    return 2.0 * lcs_str(q, name) / (double)(strlen(q) + strlen(name));
}

/* Longest Common Subsequence of two integer sequences, with reconstruction */
static int lcs_int(const int *a, int n, const int *b, int m, int *out) {
    static int dp[MAX_LOC + 1][MAX_LOC + 1];
    int i, j, k;
    for (i = 0; i <= n; i++)
        for (j = 0; j <= m; j++) {
            if (!i || !j) dp[i][j] = 0;
            else if (a[i - 1] == b[j - 1]) dp[i][j] = dp[i - 1][j - 1] + 1;
            else dp[i][j] = dp[i - 1][j] > dp[i][j - 1] ? dp[i - 1][j] : dp[i][j - 1];
        }
    k = dp[n][m]; i = n; j = m;
    while (i > 0 && j > 0) {
        if (a[i - 1] == b[j - 1]) { out[--k] = a[i - 1]; i--; j--; }
        else if (dp[i - 1][j] >= dp[i][j - 1]) i--;
        else j--;
    }
    return dp[n][m];
}

/* ============================================================================
 *  9. PLACE PICKER  (type to filter, ↑/↓ to move, Enter to choose)
 *     The list updates on every key press and says which search found it:
 *     an ID, an exact name (binary search), part of a name (linear search)
 *     or, when nothing matches, the closest names by LCS similarity.
 * ==========================================================================*/
#define PICK_NONE  (-2)            /* the extra first choice (e.g. "Done")   */
#define PICK_ROWS  6               /* list rows shown under the prompt       */
enum { MATCH_ALL, MATCH_ID, MATCH_EXACT, MATCH_PART, MATCH_SIMILAR, MATCH_NONE };

/* fills out[] with the places matching q, best first; returns the count */
static int match_places(const char *q, int exclude, int *out, int *kind) {
    int n = 0, i, pass;
    if (!*q) {
        for (i = 0; i < nL; i++) if (i != exclude) out[n++] = i;
        *kind = MATCH_ALL;
        return n;
    }
    if (is_number(q) && *q != '-' && *q != '+') {               /* by ID */
        int id = atoi(q);
        if (id >= 0 && id < nL && id != exclude) out[n++] = id;
        for (i = 0; i < nL; i++) {
            char s[12];
            snprintf(s, sizeof s, "%d", i);
            if (i != id && i != exclude && !strncmp(s, q, strlen(q))) out[n++] = i;
        }
        *kind = n ? MATCH_ID : MATCH_NONE;
        return n;
    }
    i = find_exact(q, 0);                                       /* binary search */
    if (i >= 0 && i != exclude) out[n++] = i;
    *kind = n ? MATCH_EXACT : MATCH_PART;
    for (pass = 0; pass < 2; pass++)          /* linear search: prefixes first */
        for (i = 0; i < nL; i++) {
            int j, dup = 0;
            if (i == exclude || !ci_contains(L[i].name, q) || (pass == 0) != ci_starts(L[i].name, q)) continue;
            for (j = 0; j < n; j++) if (out[j] == i) dup = 1;
            if (!dup) out[n++] = i;
        }
    if (n) return n;
    {                                                           /* LCS similarity */
        double s[MAX_LOC];
        int k;
        for (i = 0; i < nL; i++) {
            s[i] = name_similarity(q, L[i].name);
            if (i == exclude || s[i] < 0.4) continue;
            for (k = n; k > 0 && s[out[k - 1]] < s[i]; k--) out[k] = out[k - 1];   /* insertion */
            out[k] = i; n++;
        }
        if (n > 3) n = 3;
        *kind = n ? MATCH_SIMILAR : MATCH_NONE;
    }
    return n;
}

static void pick_trace(const char *q) {          /* Trace Mode: how it was found */
    int i, k = 0, best = -1;
    double bs = 0;
    if (!*q || is_number(q)) return;
    if (find_exact(q, 1) >= 0) return;
    for (i = 0; i < nL; i++) if (ci_contains(L[i].name, q)) k++;
    tr(BOLD "Linear search" RST " for \"%s\" inside names: %d comparisons, %d match(es)", q, nL, k);
    if (k) return;
    for (i = 0; i < nL; i++) { double s = name_similarity(q, L[i].name); if (s > bs) { bs = s; best = i; } }
    if (best >= 0) tr(BOLD "LCS similarity" RST ": closest name \"%s\" (%.0f%%)", L[best].name, bs * 100);
}

/* In a terminal: a live list. In scripted tests (no terminal) a text line
 * is typed into the box and Enter is pressed, "up"/"down"/"esc" are keys. */
static int pick_key(char *q, size_t qsize) {
    if (!g_tty) {
        char line[128];
        int k;
        if (!fgets(line, sizeof line, stdin)) graceful_exit();
        trim(line);
        if (!line[0]) return K_ENTER;
        if ((k = key_word(line)) != K_NONE) return k;
        snprintf(q, qsize, "%.*s", (int)qsize - 1, line);
        return K_ENTER;
    }
    return read_key();
}

/* Asks for one place. def = place highlighted at first (-1: none).
 * none_label adds an extra first choice that returns PICK_NONE.
 * Returns the place, PICK_NONE, or -1 when the user pressed Esc.          */
static int pick_place(const char *label, int exclude, int def, const char *none_label) {
    char q[40] = "", prevq[40] = "\x01";              /* prevq: text the list was built for */
    int sel = 0, top = 0;
    printf(SHOW_CUR);
    for (;;) {
        int m[MAX_LOC + 1], n, kind, k, i, total, first;
        char info[160];
        n = match_places(q, exclude, m + 1, &kind);
        first = (none_label && !*q) ? 0 : 1;          /* m[0] = the "none" row */
        if (first == 0) m[0] = PICK_NONE;
        total = n + 1 - first;
        if (strcmp(q, prevq)) {                       /* new text: pick a start row */
            sel = 0;
            if (!*q && def >= 0) for (i = 0; i < total; i++) if (m[first + i] == def) sel = i;
            strcpy(prevq, q);
        }
        if (sel >= total) sel = total - 1;
        if (sel < 0) sel = 0;
        if (sel < top) top = sel;
        if (sel >= top + PICK_ROWS) top = sel - PICK_ROWS + 1;
        switch (kind) {
            case MATCH_ALL:     snprintf(info, sizeof info, "%d places · type a name, part of a name, or an ID",
                    nL); break;
            case MATCH_ID:      snprintf(info, sizeof info, "matched by ID"); break;
            case MATCH_EXACT:   snprintf(info, sizeof info, "exact name · binary search on Merge-Sorted names"); break;
            case MATCH_PART:    snprintf(info, sizeof info, "%d match%s · linear search", n, n == 1 ? "" : "es"); break;
            case MATCH_SIMILAR: snprintf(info, sizeof info,
                    YEL "no match · did you mean?" RST GRY " (LCS similarity)"); break;
            default:            snprintf(info, sizeof info, RED "no place matches \"%s\"" RST, q); break;
        }
        /* prompt line, PICK_ROWS list rows, info line; then back to the prompt */
        printf("\r" EOL "  " CYN "›" RST " %s: " WHT BOLD "%s" RST, label, q);
        for (i = 0; i < PICK_ROWS; i++) {
            int r = top + i;
            printf("\n" EOL);
            if (r >= total) continue;
            if (m[first + r] == PICK_NONE)
                printf("    %s %s " RST, r == sel ? SELBG "▶" : " ", none_label);
            else {
                int id = m[first + r];
                printf("    %s %2d  %-" NW "s " RST "%s", r == sel ? SELBG "▶" : " " GRY, id, L[id].name,
                       L[id].rating ? YEL "★" RST : "");
            }
        }
        printf("\n" EOL "    " GRY "%s%s" RST, info, total > PICK_ROWS ? "  ·  ↑↓ for more" : "");
        if (g_tty) printf(CUR_UP CUR_RIGHT, PICK_ROWS + 1, g_margin + 6 + vis_len(label) + (int)strlen(q));
        else printf("\n");
        k = pick_key(q, sizeof q);
        if (k == K_ENTER && !g_tty && strcmp(q, prevq)) {   /* a typed line came in */
            n = match_places(q, exclude, m + 1, &kind);
            first = (none_label && !*q) ? 0 : 1;
            if (first == 0) m[0] = PICK_NONE;
            total = n + 1 - first;
            sel = 0;
            strcpy(prevq, q);
        }
        if (k == K_UP && sel > 0) sel--;
        else if ((k == K_DOWN || k == K_TAB) && sel < total - 1) sel++;
        else if (k == K_PGUP) sel -= PICK_ROWS;
        else if (k == K_PGDN) sel += PICK_ROWS;
        else if (k == K_BACK) { if (*q) q[strlen(q) - 1] = 0; }
        else if (k == K_ESC) {
            if (g_tty) printf("\r" EOL "  " CYN "›" RST " %s: " GRY "cancelled" RST "\n" EOS, label);
            return -1;
        }
        else if (k == K_ENTER) {
            int id;
            if (total <= 0) {
                if (!g_tty) printf("  " RED "✖ " RST "No place matches \"%s\".\n", q);
                q[0] = 0;
                continue;
            }
            if (sel >= total) sel = total - 1;
            id = m[first + sel];
            printf("\r" EOL);
            if (id == PICK_NONE) printf("  " CYN "›" RST " %s: " GRY "%s" RST "\n" EOS, label, none_label);
            else {
                printf("  " CYN "›" RST " %s: " WHT BOLD "%s" RST GRY "  (ID %d)" RST "\n" EOS, label, L[id].name, id);
                if (g_trace) pick_trace(q);
            }
            return id;
        }
        else if (k > 31 && k < 127 && strlen(q) < sizeof q - 1) {
            size_t l = strlen(q);
            q[l] = (char)k; q[l + 1] = 0;
        }
    }
}

static int pick_location(const char *label, int exclude) { return pick_place(label, exclude, -1, NULL); }

/* asks From and To, remembering the last answers; 0 when cancelled */
static int pick_from_to(int *s, int *t) {
    if ((*s = pick_place("From", -1, g_last_from, NULL)) < 0) return 0;
    if ((*t = pick_place("To", *s, g_last_to, NULL)) < 0) return 0;
    g_last_from = *s; g_last_to = *t;
    return 1;
}

/* ============================================================================
 * 10. GRAPH ALGORITHMS  (Dijkstra, BFS, path rebuilding)
 * ==========================================================================*/

/* Dijkstra, O(V²) with an adjacency matrix. m chooses the edge weight.     */
static void dijkstra(int src, int m, double *dist, int *par, int trace) {
    int done[MAX_LOC], i, v, step = 0;
    for (i = 0; i < nL; i++) { dist[i] = INF; par[i] = -1; done[i] = 0; }
    dist[src] = 0;
    if (trace) tr("init: dist[%s] = 0, every other location = ∞   (weight = %s)", L[src].name, METRIC_NAME[m]);
    for (;;) {
        int u = -1;
        for (i = 0; i < nL; i++)
            if (!done[i] && dist[i] < INF && (u < 0 || dist[i] < dist[u])) u = i;
        if (u < 0) break;
        done[u] = 1; step++;
        if (trace) { char b[32]; fmt_metric(dist[u], m, b); tr(BOLD "step %2d" RST "  settle " CYN "%-16s" RST " %s",
                step, L[u].name, b); }
        for (v = 0; v < nL; v++) {
            int r = adj[u][v];
            double nd;
            if (!usable(r) || done[v]) continue;
            nd = dist[u] + road_w(r, m);
            if (nd < dist[v] - 1e-9) {
                if (trace) {
                    char o[32] = "∞", nb[32];
                    if (dist[v] < INF) fmt_metric(dist[v], m, o);
                    fmt_metric(nd, m, nb);
                    tr("         relax %-16s %10s → " GRN "%s" RST, L[v].name, o, nb);
                }
                dist[v] = nd; par[v] = u;
            }
        }
    }
    if (trace) tr("done: %d locations settled", step);
}

/* Breadth-First Search: hop count from src (each road = 1 hop).
 * Among routes with the same number of roads it keeps the shortest one:
 * a place found again on the same level switches to the nearer parent.
 * (BFS finishes a whole level before the next, so the parent's km is final.) */
static void bfs(int src, int *hops, int *par, int trace) {
    int q[MAX_LOC], h = 0, t = 0, i, v;
    double km[MAX_LOC];
    for (i = 0; i < nL; i++) { hops[i] = -1; par[i] = -1; km[i] = INF; }
    hops[src] = 0; km[src] = 0; q[t++] = src;
    if (trace) tr("enqueue %s (level 0)", L[src].name);
    while (h < t) {
        int u = q[h++];
        char added[512] = "", queue[512] = "";
        for (v = 0; v < nL; v++) {
            int r = adj[u][v];
            if (!usable(r)) continue;
            if (hops[v] < 0) {
                hops[v] = hops[u] + 1; par[v] = u; km[v] = km[u] + R[r].km; q[t++] = v;
                if (trace) { if (*added) cat_bounded(added, sizeof added, ", "); cat_bounded(added, sizeof added,
                        L[v].name); }
            } else if (hops[v] == hops[u] + 1 && km[u] + R[r].km < km[v] - 1e-9) {
                par[v] = u; km[v] = km[u] + R[r].km;        /* same level, shorter */
                if (trace) tr("        %s: same level, shorter via %s", L[v].name, L[u].name);
            }
        }
        if (trace) {
            for (i = h; i < t; i++) { if (i > h) cat_bounded(queue, sizeof queue, " │ "); cat_bounded(queue,
                    sizeof queue, L[q[i]].name); }
            tr("dequeue " CYN "%s" RST " (level %d)  enqueue: %s", L[u].name, hops[u], *added ? added : GRY "—" RST);
            tr("        queue: [ %s ]", queue);
        }
    }
}

/* rebuilds src → v from the parent array (recursion) */
static void build_path(const int *par, int v, int *path, int *len) {
    if (par[v] >= 0) build_path(par, par[v], path, len);
    path[(*len)++] = v;
}

/* best s → t route by metric m: 1 and the path, or 0 when unreachable */
static int best_path(int s, int t, int m, int *path, int *len) {
    double d[MAX_LOC];
    int par[MAX_LOC];
    dijkstra(s, m, d, par, 0);
    *len = 0;
    if (d[t] >= INF) return 0;
    build_path(par, t, path, len);
    return 1;
}

static void path_totals(const int *p, int len, double *km, int *mn, int *fare) {
    int i;
    *km = 0; *mn = 0; *fare = 0;
    for (i = 0; i + 1 < len; i++) {
        int r = adj[p[i]][p[i + 1]];
        if (r < 0) continue;
        *km += R[r].km; *mn += road_time(r); *fare += R[r].fare;
    }
}
static int path_free_time(const int *p, int len) {
    int i, t = 0;
    for (i = 0; i + 1 < len; i++) if (adj[p[i]][p[i + 1]] >= 0) t += R[adj[p[i]][p[i + 1]]].min;
    return t;
}

/* ============================================================================
 * 11. ROUTE DISPLAY
 * ==========================================================================*/
/* coloured chain:  Start → stop → stop → End   (mark[] highlights nodes)   */
static void print_chain(const int *p, int len, const int *mark) {
    static char toks[ROUTE_MAX][TOK_W];
    int i;
    for (i = 0; i < len && i < ROUTE_MAX; i++) {
        const char *col = (i == 0) ? GRN BOLD : (i == len - 1) ? MAG BOLD : (mark && mark[p[i]]) ? YEL : WHT;
        snprintf(toks[i], TOK_W, "%s%s" RST, col, L[p[i]].name);
    }
    box_flow(toks, len, GRY " → " RST, 0);
}

static void route_card(const char *title, const int *p, int len, int hl) {
    double km; int mn, fare, i, pad;
    char a[32], b[32], c[32], left[200];
    path_totals(p, len, &km, &mn, &fare);
    box_top(title);
    print_chain(p, len, NULL);
    box_sep();
    box_line(GRY "%2s  %-" NW "s %-" NW "s %8s %8s %8s" RST, "#", "From", "To", "km", "min", "Tk");
    for (i = 0; i + 1 < len; i++) {
        int r = adj[p[i]][p[i + 1]];
        snprintf(a, sizeof a, "%s%8.1f" RST, hl == M_DIST ? CYN : "", R[r].km);
        if (R[r].traffic) snprintf(b, sizeof b, "%s%7d" RST "%s●" RST, hl == M_TIME ? CYN : "", road_time(r),
                TRAFFIC_COL[R[r].traffic]);
        else snprintf(b, sizeof b, "%s%7d " RST, hl == M_TIME ? CYN : "", road_time(r));
        snprintf(c, sizeof c, "%s%8d" RST, hl == M_FARE ? CYN : "", R[r].fare);
        box_line(GRY "%2d" RST "  %-" NW "." NW "s %-" NW "." NW "s %s %s %s", i + 1, L[p[i]].name, L[p[i + 1]].name,
                a, b, c);
    }
    box_sep();
    snprintf(a, sizeof a, "%s%8.1f" RST, hl == M_DIST ? CYN BOLD : BOLD, km);
    snprintf(b, sizeof b, "%s%8d" RST, hl == M_TIME ? CYN BOLD : BOLD, mn);
    snprintf(c, sizeof c, "%s%8d" RST, hl == M_FARE ? CYN BOLD : BOLD, fare);
    snprintf(left, sizeof left, BOLD "    TOTAL" RST GRY "  %d road%s, %d stop%s between" RST,
             len - 1, len - 1 == 1 ? "" : "s", len - 2, len - 2 == 1 ? "" : "s");
    pad = 2 + 2 + 19 + 1 + 19 - vis_len(left);      /* line up with the km column */
    box_line("%s%*s %s %s %s", left, pad < 1 ? 1 : pad, "", a, b, c);
    box_bottom();
}

static void no_route_box(int s, int t) {
    box_top("No route found");
    box_line(RED BOLD "✖ No open road connection between these places:" RST);
    box_line("   " BOLD "%s" RST GRY "  ⇢  " RST BOLD "%s" RST, L[s].name, L[t].name);
    box_line(GRY "   Some roads may be closed. See the City Map (traffic & closures)." RST);
    box_bottom();
}

/* short "via A, B…" text for compact tables */
static void via_text(const int *p, int len, char *out, int maxw) {
    int i;
    if (len <= 2) { strcpy(out, "direct road"); return; }
    strcpy(out, "via ");
    for (i = 1; i < len - 1; i++) {
        if ((int)(strlen(out) + strlen(L[p[i]].name) + 2) > maxw) { strcat(out, "…"); return; }
        if (i > 1) strcat(out, ", ");
        strcat(out, L[p[i]].name);
    }
}

/* one-line summary under a route map */
static void route_summary(const int *p, int len) {
    double km;
    int mn, fare, free_t = path_free_time(p, len);
    path_totals(p, len, &km, &mn, &fare);
    printf("  " GRN BOLD "%s" RST GRY " → " RST MAG BOLD "%s" RST "   %.1f km " GRY "·" RST " %d min",
           L[p[0]].name, L[p[len - 1]].name, km, mn);
    if (mn > free_t) printf(RED " (+%d traffic)" RST, mn - free_t);
    printf(GRY " ·" RST " Tk %d " GRY "·" RST " %d stop%s" EOL "\n", fare, len - 2, len - 2 == 1 ? "" : "s");
}

/* ============================================================================
 * 12. CITY MAP: LAYOUT & ROAD ROUTING
 *
 *  Every place is a "station": its dot plus its name on one row. A road
 *  may enter a station from any side: above or below the dot or any letter
 *  of the name, or at either end. With that many entrances no two roads
 *  ever have to share a line.
 *
 *  Each road is routed on the character grid with Dijkstra's algorithm,
 *  using only horizontal and vertical steps, with a cost for every turn
 *  (so roads stay straight) and for every crossing. Each cell remembers
 *  which of its four sides each road leaves through (N=1 E=2 S=4 W=8); the
 *  glyph is chosen from that 4-bit mask, so lines always join up cleanly.
 *  Rules that keep the map readable:
 *    - a road never runs on top of another road; it may only cross one
 *      at a right angle, and never right next to a station,
 *    - another road may pass along a name (above or below it) but never
 *      turn there, so a line touching a name always belongs to that place.
 * ==========================================================================*/
static int g_map_ids   = 0;               /* label places by ID instead of name      */
static int g_map_ascii = 0;               /* draw roads with + - | instead of lines  */

enum { DN = 0, DE = 1, DS = 2, DW = 3 };
static const int DXS[4] = { 0, 1, 0, -1 }, DYS[4] = { -1, 0, 1, 0 };   /* N E S W */
#define MAXCR        6                    /* roads that may share one cell (fallback) */
#define RP_MAX       400                  /* longest drawn road, in cells            */
#define TURN_COST    4
#define CROSS_COST   22
#define NAME_PORT    2                    /* entering at a letter, not the dot       */
#define PASS_NAME    3                    /* passing along someone else's name       */
#define LAYOUT_TRIES 40                   /* routing orders tried; the cleanest wins */

typedef struct { unsigned char n; short road[MAXCR]; unsigned char mask[MAXCR]; } RCell;
static RCell g_rc[MAP_H][MAP_W];          /* roads drawn in each cell                */
static short g_body[MAP_H][MAP_W];        /* station (dot + name) covering the cell  */
static char  g_lab[MAP_H][MAP_W];         /* letter of a name drawn in the cell      */
static short g_pown[MAP_H][MAP_W][2];     /* stations a road may enter from here     */
static char  g_pdir[MAP_H][MAP_W][2];     /* direction from the cell into that one   */
static char  g_pcost[MAP_H][MAP_W][2];    /* extra cost of that entrance             */
static char  g_pass[MAP_H][MAP_W];        /* beside a name: others pass straight     */
static char  g_nocross[MAP_H][MAP_W];     /* too close to a station for a crossing   */
static int   g_x0[MAX_LOC], g_x1[MAX_LOC];/* station span on its row                 */
static short g_rp[MAX_ROAD][RP_MAX], g_rplen[MAX_ROAD];   /* cells of each road     */
static int   g_unrouted, g_layout_valid, g_last_cost;
static unsigned long g_layout_sig;

static const char *GL_LIGHT[16] = { " ", "│", "─", "╰", "│", "│", "╭", "├", "─", "╯", "─", "┴", "╮", "┤", "┬", "┼" };
static const char *GL_HEAVY[16] = { " ", "┃", "━", "┗", "┃", "┃", "┏", "┣", "━", "┛", "━", "┻", "┓", "┫", "┳", "╋" };
static const char *GL_ASCII[16] = { " ", "|", "-", "+", "|", "|", "+", "+", "-", "+", "-", "+", "+", "+", "+", "+" };

static int in_map(int x, int y) { return x >= 0 && y >= 0 && x < MAP_W && y < MAP_H; }

/* ---- stations: dot + name, placed before any road ---- */
static int span_free(int x0, int x1, int y, int self, const int *placed) {
    int j;
    if (x0 < 0 || x1 >= MAP_W) return 0;
    for (j = 0; j < nL; j++) {
        int jx0, jx1, dy = abs(L[j].y - y);
        if (j == self || dy > 1) continue;
        jx0 = placed[j] ? g_x0[j] : L[j].x;
        jx1 = placed[j] ? g_x1[j] : L[j].x;
        if (dy == 0 && x0 <= jx1 + 3 && jx0 <= x1 + 3) return 0;     /* same row: room for both ends */
        if (dy == 1 && x0 <= jx1 + 1 && jx0 <= x1 + 1) return 0;     /* next row: never stacked      */
    }
    return 1;
}
static void put_station(int i, int x0, int x1, const char *text, int text_x) {
    int k;
    g_x0[i] = x0; g_x1[i] = x1;
    for (k = x0; k <= x1; k++) g_body[L[i].y][k] = (short)i;
    for (k = 0; text && text[k]; k++) g_lab[L[i].y][text_x + k] = text[k];
}
static void place_stations(void) {
    int placed[MAX_LOC], i, a;
    for (i = 0; i < nL; i++) placed[i] = 0;
    for (i = 0; i < nL; i++) {
        char id[8];
        int x = L[i].x, y = L[i].y, len, done = 0;
        snprintf(id, sizeof id, "%d", i);
        for (a = 0; a < 2 && !done; a++) {           /* the name, else the ID */
            const char *t = (a == 0 && !g_map_ids) ? L[i].name : id;
            len = (int)strlen(t);
            /* "● Name " or " Name ●": the blank keeps a road at the end off the letters */
            if (span_free(x, x + 2 + len, y, i, placed))      { put_station(i, x, x + 2 + len, t, x + 2); done = 1; }
            else if (span_free(x - 2 - len, x, y, i, placed)) { put_station(i, x - 2 - len, x, t,
                    x - 1 - len); done = 1; }
        }
        if (!done) put_station(i, x, x, NULL, 0);    /* no room: the dot alone */
        placed[i] = 1;
    }
}

static void add_port(int x, int y, int i, int dir_in, int cost) {
    int k;
    if (!in_map(x, y) || g_body[y][x] >= 0) return;
    for (k = 0; k < 2; k++)
        if (g_pown[y][x][k] < 0) { g_pown[y][x][k] = (short)i; g_pdir[y][x][k] = (char)dir_in; g_pcost[y][x][k] = (char)cost; return; }
}
static void mark_entrances(void) {
    int i, c, dy;
    for (i = 0; i < nL; i++) {
        int x = L[i].x, y = L[i].y;
        for (c = g_x0[i]; c <= g_x1[i]; c++) {
            int letter = g_lab[y][c] != 0, dot = c == x;
            if (!letter && !dot) {                         /* the gap between dot and name */
                if (in_map(c, y - 1)) g_pass[y - 1][c] = 1;
                if (in_map(c, y + 1)) g_pass[y + 1][c] = 1;
                continue;
            }
            add_port(c, y - 1, i, DS, dot ? 0 : NAME_PORT);
            add_port(c, y + 1, i, DN, dot ? 0 : NAME_PORT);
            if (letter) {
                if (in_map(c, y - 1)) g_pass[y - 1][c] = 1;
                if (in_map(c, y + 1)) g_pass[y + 1][c] = 1;
            }
        }
        add_port(g_x0[i] - 1, y, i, DE, g_x0[i] == x ? 0 : 1);
        add_port(g_x1[i] + 1, y, i, DW, g_x1[i] == x ? 0 : 1);
        for (dy = -1; dy <= 1; dy++)
            for (c = g_x0[i] - 2; c <= g_x1[i] + 2; c++)
                if (in_map(c, y + dy)) g_nocross[y + dy][c] = 1;
    }
}
static int port_slot(int x, int y, int i) {
    if (i < 0) return -1;
    if (g_pown[y][x][0] == i) return 0;
    if (g_pown[y][x][1] == i) return 1;
    return -1;
}
static int other_port(int x, int y, int a, int b) {
    int k;
    for (k = 0; k < 2; k++) if (g_pown[y][x][k] >= 0 && g_pown[y][x][k] != a && g_pown[y][x][k] != b) return 1;
    return 0;
}

/* ---- tiny binary heap for the grid Dijkstra ---- */
#define NST    (MAP_W * MAP_H * 4)        /* state = cell × direction of arrival */
#define HP_MAX (NST * 4 + 64)
static int hp_n, hp_c[HP_MAX], hp_s[HP_MAX], g_dd[NST + 1], g_pv[NST + 1];
static void hp_push(int c, int s) {
    int i;
    if (hp_n >= HP_MAX) return;
    i = hp_n++;
    while (i > 0) {
        int p = (i - 1) / 2;
        if (hp_c[p] <= c) break;
        hp_c[i] = hp_c[p]; hp_s[i] = hp_s[p]; i = p;
    }
    hp_c[i] = c; hp_s[i] = s;
}
static int hp_pop(int *c, int *s) {
    int lc, ls, i = 0;
    if (!hp_n) return 0;
    *c = hp_c[0]; *s = hp_s[0];
    lc = hp_c[--hp_n]; ls = hp_s[hp_n];
    for (;;) {
        int l = 2 * i + 1;
        if (l >= hp_n) break;
        if (l + 1 < hp_n && hp_c[l + 1] < hp_c[l]) l++;
        if (hp_c[l] >= lc) break;
        hp_c[i] = hp_c[l]; hp_s[i] = hp_s[l]; i = l;
    }
    hp_c[i] = lc; hp_s[i] = ls;
    return 1;
}
static int st_id(int x, int y, int d) { return (y * MAP_W + x) * 4 + d; }

/* roads beside (not along) a free cell: keeps parallel roads apart */
static int crowding(int x, int y, int dir) {
    int s, pen = 0;
    for (s = 0; s < 4; s++) {
        int sx = x + DXS[s], sy = y + DYS[s];
        if (s == dir || s == (dir + 2) % 4) continue;
        if (in_map(sx, sy) && g_rc[sy][sx].n) pen += 2;
    }
    return pen;
}

/* an entrance right next to another used entrance of the same station:
 * two roads side by side ("││") would be hard to tell apart              */
static int door_crowded(int x, int y, int i) {
    int s;
    for (s = 0; s < 4; s++) {
        int nx = x + DXS[s], ny = y + DYS[s];
        if (in_map(nx, ny) && g_rc[ny][nx].n && port_slot(nx, ny, i) >= 0) return 1;
    }
    return 0;
}

/* cost to step into (x,y) moving in direction dir on road a → b, -1 = no */
static int enter_cost(int x, int y, int dir, int a, int b, int relaxed) {
    RCell *c;
    int k;
    if (!in_map(x, y) || g_body[y][x] >= 0) return -1;
    c = &g_rc[y][x];
    if ((k = port_slot(x, y, b)) >= 0) {                     /* b's entrance */
        if (c->n || door_crowded(x, y, b)) return relaxed ? 60 : -1;
        return 1 + g_pcost[y][x][k];
    }
    if (port_slot(x, y, a) >= 0 || other_port(x, y, a, b) || g_pass[y][x]) {
        int horiz = dir == DE || dir == DW;                   /* along a name */
        if (g_pass[y][x] && horiz && !c->n) return 1 + PASS_NAME;
        return relaxed ? 80 : -1;
    }
    if (!c->n) return 1 + crowding(x, y, dir);
    if (c->n == 1 && !g_nocross[y][x]) {                     /* right-angle crossing */
        int m = c->mask[0];
        if ((m == 10 && (dir == DN || dir == DS)) || (m == 5 && (dir == DE || dir == DW))) return 1 + CROSS_COST;
    }
    return relaxed ? 60 : -1;
}

static void cell_add(int x, int y, int r, int bits) {
    RCell *c = &g_rc[y][x];
    int k;
    for (k = 0; k < c->n; k++) if (c->road[k] == r) { c->mask[k] |= (unsigned char)bits; return; }
    if (c->n < MAXCR) { c->road[c->n] = (short)r; c->mask[c->n] = (unsigned char)bits; c->n++; }
}

/* draws road r into the cells seq[0..n-1] (first touches a, last touches b) */
static void lay_road(int r, const int *seq, int n, int din_a, int din_b) {
    int k;
    g_rplen[r] = 0;
    for (k = 0; k < n; k++) {
        int x = seq[k] % MAP_W, y = seq[k] / MAP_W, bits = 0;
        if (k == 0) bits |= 1 << din_a;
        if (k == n - 1) bits |= 1 << din_b;
        if (k > 0) {
            int px = seq[k - 1] % MAP_W, py = seq[k - 1] / MAP_W;
            bits |= 1 << (py < y ? DN : px > x ? DE : py > y ? DS : DW);
        }
        if (k < n - 1) {
            int nx = seq[k + 1] % MAP_W, ny = seq[k + 1] / MAP_W;
            bits |= 1 << (ny < y ? DN : nx > x ? DE : ny > y ? DS : DW);
        }
        cell_add(x, y, r, bits);
        if (g_rplen[r] < RP_MAX) g_rp[r][g_rplen[r]++] = (short)seq[k];
    }
}

static int route_road(int r, int relaxed) {
    int a = R[r].u, b = R[r].v, i, d, cost, s, x, y;
    int seq[RP_MAX], nc = 0, cells[RP_MAX];
    const int GOAL = NST;
    for (i = 0; i <= NST; i++) g_dd[i] = 0x3fffffff;
    hp_n = 0;
    /* start from every entrance of station a */
    for (y = 0; y < MAP_H; y++)
        for (x = 0; x < MAP_W; x++) {
            int ka = port_slot(x, y, a), kb, out, c;
            if (ka < 0) continue;
            if ((kb = port_slot(x, y, b)) >= 0 && (!g_rc[y][x].n || relaxed)) {   /* one cell joins both */
                seq[0] = y * MAP_W + x;
                lay_road(r, seq, 1, g_pdir[y][x][ka], g_pdir[y][x][kb]);
                g_last_cost = 1;
                return 1;
            }
            if ((g_rc[y][x].n || door_crowded(x, y, a)) && !relaxed) continue;
            out = (g_pdir[y][x][ka] + 2) % 4;                 /* leaving the station */
            c = 1 + g_pcost[y][x][ka] + (g_rc[y][x].n || door_crowded(x, y, a) ? 60 : 0);
            s = st_id(x, y, out);
            if (c < g_dd[s]) { g_dd[s] = c; g_pv[s] = -1; hp_push(c, s); }
        }
    while (hp_pop(&cost, &s)) {
        int kb, straight_only;
        if (cost > g_dd[s]) continue;
        if (s == GOAL) break;
        d = s % 4; x = (s / 4) % MAP_W; y = (s / 4) / MAP_W;
        if ((kb = port_slot(x, y, b)) >= 0) {                 /* at b's door: go in */
            int nd = cost + 1 + (g_pdir[y][x][kb] != d ? TURN_COST : 0);
            if (nd < g_dd[GOAL]) { g_dd[GOAL] = nd; g_pv[GOAL] = s; hp_push(nd, GOAL); }
            continue;
        }
        /* on a crossing or along a name the road must keep going straight */
        straight_only = g_rc[y][x].n > 0 || g_pass[y][x] || port_slot(x, y, a) >= 0 || other_port(x, y, a, b);
        if (g_pv[s] == -1) straight_only = 0;                 /* a's own door: may turn */
        for (i = 0; i < 4; i++) {
            int nx = x + DXS[i], ny = y + DYS[i], c, nd;
            if (i == (d + 2) % 4 || (straight_only && i != d)) continue;
            if ((c = enter_cost(nx, ny, i, a, b, relaxed)) < 0) continue;
            nd = cost + c + (i != d ? TURN_COST : 0);
            {
                int ns = st_id(nx, ny, i);
                if (nd < g_dd[ns]) { g_dd[ns] = nd; g_pv[ns] = s; hp_push(nd, ns); }
            }
        }
    }
    if (g_dd[GOAL] >= 0x3fffffff) return 0;
    g_last_cost = g_dd[GOAL];
    for (s = g_pv[GOAL]; s >= 0 && nc < RP_MAX; s = g_pv[s]) cells[nc++] = s / 4;
    for (i = 0; i < nc; i++) seq[i] = cells[nc - 1 - i];      /* a-side first */
    {
        int fx = seq[0] % MAP_W, fy = seq[0] / MAP_W, lx = seq[nc - 1] % MAP_W, ly = seq[nc - 1] / MAP_W;
        lay_road(r, seq, nc, g_pdir[fy][fx][port_slot(fx, fy, a)], g_pdir[ly][lx][port_slot(lx, ly, b)]);
    }
    return 1;
}

static unsigned long layout_signature(void) {
    unsigned long h = 5381;
    int i;
#define MIX(v) (h = h * 33u + (unsigned long)(v))
    MIX(nL); MIX(nR); MIX(g_map_ids);
    for (i = 0; i < nL; i++) { MIX(L[i].x); MIX(L[i].y); MIX(strlen(L[i].name)); }
    for (i = 0; i < nR; i++) { MIX(R[i].u); MIX(R[i].v); }
#undef MIX
    return h;
}

static void build_layout(void) {
    static RCell best_rc[MAP_H][MAP_W];
    static short best_rp[MAX_ROAD][RP_MAX], best_len[MAX_ROAD];
    int x, y, i, k, t, order[MAX_ROAD], len[MAX_ROAD], cur[MAX_ROAD], best_unrouted = 0;
    long best = -1;
    unsigned long seed = 12345;
    for (y = 0; y < MAP_H; y++)
        for (x = 0; x < MAP_W; x++) {
            g_rc[y][x].n = 0; g_body[y][x] = -1; g_lab[y][x] = 0; g_pass[y][x] = 0; g_nocross[y][x] = 0;
            for (k = 0; k < 2; k++) g_pown[y][x][k] = -1;
        }
    place_stations();
    mark_entrances();
    /* route short roads first: they get the straight, direct corridors */
    for (i = 0; i < nR; i++) {                       /* insertion sort by length */
        int j = i;
        len[i] = abs(L[R[i].u].x - L[R[i].v].x) + 2 * abs(L[R[i].u].y - L[R[i].v].y);
        while (j > 0 && len[order[j - 1]] > len[i]) { order[j] = order[j - 1]; j--; }
        order[j] = i;
    }
    /* Try several routing orders (shortest first, longest first, then shuffled)
     * and keep the layout with the lowest total cost: fewer turns, fewer
     * crossings, shorter roads.                                              */
    for (t = 0; t < LAYOUT_TRIES; t++) {
        long score = 0;
        int unr = 0;
        for (i = 0; i < nR; i++) cur[i] = t == 1 ? order[nR - 1 - i] : order[i];
        if (t >= 2)                                  /* Fisher-Yates shuffle */
            for (i = nR - 1; i > 0; i--) {
                int j, tmp;
                seed = seed * 1103515245u + 12345u;
                j = (int)((seed >> 16) % (unsigned long)(i + 1));
                tmp = cur[i]; cur[i] = cur[j]; cur[j] = tmp;
            }
        for (y = 0; y < MAP_H; y++) for (x = 0; x < MAP_W; x++) g_rc[y][x].n = 0;
        for (i = 0; i < nR; i++) {
            int r = cur[i];
            g_rplen[r] = 0;
            if (route_road(r, 0) || route_road(r, 1)) score += g_last_cost;
            else { unr++; score += 100000; }
        }
        if (best < 0 || score < best) {
            best = score; best_unrouted = unr;
            memcpy(best_rc, g_rc, sizeof g_rc);
            memcpy(best_rp, g_rp, sizeof(short) * RP_MAX * nR);
            memcpy(best_len, g_rplen, sizeof(short) * nR);
        }
    }
    memcpy(g_rc, best_rc, sizeof g_rc);
    memcpy(g_rp, best_rp, sizeof(short) * RP_MAX * nR);
    memcpy(g_rplen, best_len, sizeof(short) * nR);
    g_unrouted = best_unrouted;
}

static void ensure_layout(void) {
    unsigned long sig = layout_signature();
    if (g_layout_valid && sig == g_layout_sig) return;
    build_layout();
    g_layout_sig = sig;
    g_layout_valid = 1;
}

/* ============================================================================
 * 13. CITY MAP: DRAWING
 * ==========================================================================*/
typedef struct {
    const int *path; int plen;             /* route to highlight (consecutive places) */
    const unsigned char *edge_hl;          /* per-road highlight, e.g. a spanning tree */
    const char *const *node_col;           /* per-place colour, e.g. regions          */
    const char *marks;                     /* per-place symbol, e.g. errand numbers   */
} MapOpts;

/* glyph for a cell: only the arms of highlighted roads are drawn bold */
static const char *road_glyph(int all, int bold) {
    if (g_map_ascii) return GL_ASCII[all];
    if (!bold) return GL_LIGHT[all];
    if (bold == all) return GL_HEAVY[all];
    if (all == 15 && bold == 5)  return "╂";       /* bold vertical crosses a thin road   */
    if (all == 15 && bold == 10) return "┿";       /* bold horizontal crosses a thin road */
    return GL_HEAVY[all];
}

static void map_draw(const char *title, const MapOpts *o) {
    static unsigned char on_route[MAX_ROAD];
    static char mark[MAP_H][MAP_W];
    int onpath[MAX_LOC], x, y, i, r;
    int has_path = o && o->path && o->plen > 0;
    int focus = has_path || (o && o->edge_hl);
    char ttl[200];

    ensure_layout();
    for (i = 0; i < nL; i++) onpath[i] = 0;
    for (r = 0; r < nR; r++) on_route[r] = 0;
    if (has_path) {
        for (i = 0; i < o->plen; i++) onpath[o->path[i]] = 1;
        for (i = 0; i + 1 < o->plen; i++) { int rr = adj[o->path[i]][o->path[i + 1]]; if (rr >= 0) on_route[rr] = 1; }
    }
    memset(mark, 0, sizeof mark);
    for (r = 0; r < nR; r++)                       /* ✖ in the middle of closed roads */
        if (R[r].blocked && g_rplen[r] >= 1) {
            int k, best = -1;
            for (k = 0; k < g_rplen[r]; k++) {     /* middle-most cell used by this road alone */
                int c = g_rp[r][k];
                if (g_rc[c / MAP_W][c % MAP_W].n == 1 &&
                    (best < 0 || abs(k - g_rplen[r] / 2) < abs(best - g_rplen[r] / 2))) best = k;
            }
            if (best >= 0) mark[g_rp[r][best] / MAP_W][g_rp[r][best] % MAP_W] = 1;
        }

    if (g_unrouted) snprintf(ttl, sizeof ttl, "%s  (%d road%s not drawn)", title, g_unrouted,
            g_unrouted == 1 ? "" : "s");
    else snprintf(ttl, sizeof ttl, "%s", title);
    box_top(ttl);
    for (y = 0; y < MAP_H; y++) {
        char line[4096];
        const char *cur = NULL;
        line[0] = 0;
        for (x = 0; x < MAP_W; x++) {
            const char *g = " ", *col = NULL;
            char buf[4];
            int nd = g_body[y][x];
            if (nd >= 0 && x == L[nd].x) {                         /* a place's dot */
                g = g_map_ascii ? "o" : "●";
                if (o && o->node_col) col = o->node_col[nd];
                else if (has_path && nd == o->path[0])           { g = g_map_ascii ? "@" : "◉"; col = GRN BOLD; }
                else if (has_path && nd == o->path[o->plen - 1]) { g = g_map_ascii ? "@" : "◉"; col = MAG BOLD; }
                else if (onpath[nd]) col = CYN BOLD;
                else if (has_path) col = GRY;
                else col = L[nd].rating ? YEL : WHT;
                if (o && o->marks && o->marks[nd]) {
                    buf[0] = o->marks[nd]; buf[1] = 0; g = buf;
                    col = MARKBG;
                }
            } else if (nd >= 0) {                                  /* its name */
                if (g_lab[y][x]) { buf[0] = g_lab[y][x]; buf[1] = 0; g = buf; }
                if (o && o->node_col) col = o->node_col[nd];
                else if (onpath[nd]) col = WHT BOLD;
                else if (has_path) col = GRY;
                else col = L[nd].rating ? YEL : SOFT;
            } else if (g_rc[y][x].n) {                             /* roads */
                RCell *c = &g_rc[y][x];
                int k, all = 0, bold = 0, rt = -1, worst = -1;
                for (k = 0; k < c->n; k++) {
                    int rr = c->road[k];
                    all |= c->mask[k];
                    if (on_route[rr] || (o && o->edge_hl && o->edge_hl[rr])) {
                        bold |= c->mask[k];
                        if (on_route[rr] && R[rr].traffic > rt) rt = R[rr].traffic;
                    }
                    if (!R[rr].blocked && R[rr].traffic > worst) worst = R[rr].traffic;
                }
                if (rt >= 0)        col = TRAFFIC_BOLD[rt];
                else if (bold)      col = CYN BOLD;
                else if (worst < 0) col = C_SHUT;                  /* every road here is closed */
                else if (focus)     col = C_FADE;
                else                col = worst > 0 ? TRAFFIC_COL[worst] : C_ROAD;
                g = road_glyph(all, bold);
                if (mark[y][x]) { g = g_map_ascii ? "x" : "✖"; col = RED BOLD; }
            }
            if (col != cur) { strcat(line, RST); if (col) strcat(line, col); cur = col; }
            strcat(line, g);
        }
        strcat(line, RST);
        box_line("%s", line);
    }
    box_bottom();
}

static void traffic_stats(int *cnt, int *closed, int *delay_pct) {
    int i;
    long base = 0, live = 0;
    for (i = 0; i < 4; i++) cnt[i] = 0;
    *closed = 0;
    for (i = 0; i < nR; i++) {
        if (R[i].blocked) { (*closed)++; continue; }
        cnt[R[i].traffic]++;
        base += R[i].min; live += road_time(i);
    }
    *delay_pct = base ? (int)((live - base) * 100 / base) : 0;
}

/* legend line under a map. kind: 0 traffic, 1 route, 2 spanning tree, 3 regions */
static void map_legend(int kind) {
    const char *ln = g_map_ascii ? "--" : "──", *hv = g_map_ascii ? "--" : "━━";
    const char *ln1 = g_map_ascii ? "-" : "─", *x = g_map_ascii ? "x" : "✖";
    const char *end = g_map_ascii ? "@" : "◉";
    if (kind == 1)
        printf("  " CYN BOLD "%s" RST GRY " your route   on it: " YEL BOLD "%s" RST GRY " slow  " ORG BOLD "%s" RST GRY " heavy  "
               RED BOLD "%s" RST GRY " jam     " GRN BOLD "%s" RST GRY " start  " MAG BOLD "%s" RST GRY " end" RST EOL "\n",
               hv, hv, hv, hv, end, end);
    else if (kind == 2)
        printf("  " CYN BOLD "%s" RST GRY " road kept in the network    " C_FADE "%s" RST GRY " road not needed    "
               C_SHUT "%s" RED "%s" C_SHUT "%s" RST GRY " closed" RST EOL "\n", hv, ln, ln1, x, ln1);
    else if (kind == 3)
        printf("  " GRY "Each colour is one connected region.   " C_SHUT "%s" RED "%s" C_SHUT "%s" RST GRY " closed road" RST EOL "\n",
               ln1, x, ln1);
    else {                                        /* traffic, with live counts */
        int c[4], closed, pct;
        traffic_stats(c, &closed, &pct);
        printf("  " C_ROAD "%s" RST GRY " clear   " YEL "%s %d" RST GRY " slow   " ORG "%s %d" RST GRY " heavy   "
               RED "%s %d" RST GRY " jam%s   " C_SHUT "%s" RED "%s" C_SHUT "%s" RST " %d" GRY " closed   delay " RST BOLD "+%d%%" RST EOL "\n",
               ln, ln, c[1], ln, c[2], ln, c[3], c[3] == 1 ? "" : "s", ln1, x, ln1, closed, pct);
    }
}

/* ============================================================================
 * 14. FEATURE: CITY MAP & LIVE TRAFFIC  (one screen: look, jam, close, list)
 * ==========================================================================*/
static char g_flash[256];                 /* one-line message shown on the next redraw */

static int pick_road(const char *crumb, int *a_out, int *b_out) {
    int a, b, r;
    screen(crumb);
    msg_info("Pick both ends of the road.");
    if ((a = pick_location("Road from", -1)) < 0) return -1;
    if ((b = pick_location("Road to", a)) < 0) return -1;
    r = adj[a][b];
    if (r < 0) snprintf(g_flash, sizeof g_flash, RED "✖ " RST "There is no direct road between %s and %s.",
            L[a].name, L[b].name);
    *a_out = a; *b_out = b;
    return r;
}

static void set_traffic_flow(void) {
    static const char *lv[] = { "Clear", "Slow ×1.5", "Heavy ×2", "Jam ×3" };
    int a, b, l, r = pick_road(CR_MAP " › Set Traffic", &a, &b);
    if (r < 0) return;
    if (R[r].blocked) { snprintf(g_flash, sizeof g_flash,
            YEL "▲ " RST "That road is closed. Reopen it first (X)."); return; }
    if ((l = choose_inline("Traffic level", lv, 4, R[r].traffic)) < 0) return;
    R[r].traffic = l;
    g_dirty = 1;
    snprintf(g_flash, sizeof g_flash, "%s● " RST "%s ⇄ %s is now %s%s" RST ": %d min instead of %d min.",
             TRAFFIC_COL[l], L[a].name, L[b].name, TRAFFIC_COL[l], TRAFFIC_NAME[l], road_time(r), R[r].min);
}

static int count_components(int trace);

static void toggle_closure_flow(void) {
    int a, b, before, after, r = pick_road(CR_MAP " › Close / Reopen Road", &a, &b);
    if (r < 0) return;
    before = count_components(0);
    R[r].blocked = !R[r].blocked;
    g_dirty = 1;
    after = count_components(0);
    if (R[r].blocked)
        snprintf(g_flash, sizeof g_flash, RED "✖ " RST "Closed %s ⇄ %s.%s", L[a].name, L[b].name,
                 after > before ? RED " The city is now split: some trips are impossible!" RST : "");
    else
        snprintf(g_flash, sizeof g_flash, GRN "✔ " RST "Reopened %s ⇄ %s.%s", L[a].name, L[b].name,
                 after < before ? GRN " Regions reconnected." RST : "");
}

/* rush hour: busy junctions (many roads) are more likely to jam */
static void rush_hour(void) {
    int i, c[4] = { 0, 0, 0, 0 };
    for (i = 0; i < nR; i++) {
        int roll, busy = degree(R[i].u) + degree(R[i].v);
        if (R[i].blocked) continue;
        roll = rand() % 100 + busy * 5;
        R[i].traffic = roll >= 100 ? 3 : roll >= 80 ? 2 : roll >= 55 ? 1 : 0;
        c[R[i].traffic]++;
    }
    g_dirty = 1;
    snprintf(g_flash, sizeof g_flash,
            ORG "⚑ " RST "Rush hour! " RED "%d jams" RST ", " ORG "%d heavy" RST ", " YEL "%d slow" RST
             " roads. Try Shortest Route by Time now.", c[3], c[2], c[1]);
}

typedef struct { int idx[MAX_ROAD], n; } RoadList;

static int cmp_traffic(int a, int b) {
    int ka = R[a].blocked ? 4 : R[a].traffic, kb = R[b].blocked ? 4 : R[b].traffic;
    return kb != ka ? kb - ka : a - b;
}
static int traffic_list_view(void *c, int page) {
    RoadList *x = (RoadList *)c;
    int from, to, i, pages = page_rows(x->n, 16, page, &from, &to);
    box_top("Congested and closed roads  ·  worst first (Insertion Sort)");
    box_line(GRY "%-8s %-" NW "s   %-" NW "s %8s %8s" RST, "Status", "From", "To", "normal", "now");
    for (i = from; i < to; i++) {
        Road *r = &R[x->idx[i]];
        if (r->blocked)
            box_line(RED BOLD "%-8s" RST " %-" NW "." NW "s " GRY "⇄" RST " %-" NW "." NW "s %4d min " RED "  closed" RST,
                     "CLOSED", L[r->u].name, L[r->v].name, r->min);
        else
            box_line("%s%-8s" RST " %-" NW "." NW "s " GRY "⇄" RST " %-" NW "." NW "s %4d min %s%4d min" RST,
                     TRAFFIC_BOLD[r->traffic], TRAFFIC_NAME[r->traffic], L[r->u].name, L[r->v].name, r->min,
                     TRAFFIC_COL[r->traffic], road_time(x->idx[i]));
    }
    if (!x->n) box_line(GRN "✔ " RST "Every road is clear and open.");
    box_bottom();
    return pages;
}
static void traffic_list(void) {
    static RoadList x;
    int i;
    x.n = 0;
    for (i = 0; i < nR; i++) if (R[i].blocked || R[i].traffic) x.idx[x.n++] = i;
    sort_idx(x.idx, x.n, cmp_traffic, S_INSERTION);
    {
        const View v[] = { {"List", traffic_list_view} };
        show_views(CR_MAP " › Congested Roads", v, 1, &x, NULL);
    }
}

static void feat_city_map(void) {
    g_flash[0] = 0;
    for (;;) {
        char title[160];
        int k, i;
        screen(CR_MAP);
        snprintf(title, sizeof title, "%s  ·  %d places  ·  %d roads  ·  " RST YEL "●" RST GRY " = sight",
                 g_map_name, nL, nR);
        map_draw(title, NULL);
        map_legend(0);
        printf("  %s" RST EOL "\n",
                *g_flash ? g_flash : GRY "Tip: Shortest Route by Time uses live traffic and steers around jams.");
        hint_bar("S", "Set traffic", "R", "Rush hour", "C", "Clear all", "X", "Close/reopen", "L", "List", NULL);
        printf("\n");
        hint_bar("I", g_map_ids ? "Show names" : "Show IDs", "G", g_map_ascii ? "Line style" : "ASCII style", "Esc",
                "Back", NULL);
        k = wait_key();
        g_flash[0] = 0;
        if (k > 0 && k < 256) k = tolower(k);
        if (k == 's') set_traffic_flow();
        else if (k == 'x') toggle_closure_flow();
        else if (k == 'r') rush_hour();
        else if (k == 'l') traffic_list();
        else if (k == 'i') g_map_ids = !g_map_ids;
        else if (k == 'g') g_map_ascii = !g_map_ascii;
        else if (k == 'c') {
            for (i = 0; i < nR; i++) R[i].traffic = 0;
            g_dirty = 1;
            snprintf(g_flash, sizeof g_flash, GRN "✔ " RST "All traffic cleared. (Closed roads stay closed.)");
        }
        else if (is_back(k) || k == K_ENTER) return;
    }
}

/* ============================================================================
 * 15. FEATURE: SHORTEST ROUTE  (Dijkstra)
 * ==========================================================================*/
typedef struct { int s, t, m, len; int path[MAX_LOC]; } RouteCtx;

static int route_map_view(void *c, int page) {
    RouteCtx *x = (RouteCtx *)c;
    MapOpts o;
    char title[128];
    (void)page;
    memset(&o, 0, sizeof o);
    o.path = x->path; o.plen = x->len;
    if (x->m >= 0)
        snprintf(title, sizeof title, "%s → %s  ·  best %s", L[x->s].name, L[x->t].name,
                 x->m == M_DIST ? "distance" : x->m == M_TIME ? "time (live traffic)" : "fare");
    else
        snprintf(title, sizeof title, "%s → %s  ·  fewest stops", L[x->s].name, L[x->t].name);
    map_draw(title, &o);
    map_legend(1);
    route_summary(x->path, x->len);
    return 1;
}

static int shortest_details(void *c, int page) {
    RouteCtx *x = (RouteCtx *)c;
    char title[128];
    int i, delay, free_t = path_free_time(x->path, x->len), jams = 0;
    double km;
    int mn, fa;
    (void)page;
    snprintf(title, sizeof title, "%s → %s  ·  best %s", L[x->s].name, L[x->t].name,
             x->m == M_DIST ? "distance" : x->m == M_TIME ? "time" : "fare");
    route_card(title, x->path, x->len, x->m);

    box_top("How the other criteria compare");
    box_line(GRY "%-16s %5s %8s %6s %6s   %s" RST, "Optimized for", "Stops", "km", "min", "Tk", "Route");
    for (i = 0; i < 3; i++) {
        int pp[MAX_LOC], pl;
        char via[64], lab[32];
        best_path(x->s, x->t, i, pp, &pl);
        path_totals(pp, pl, &km, &mn, &fa);
        via_text(pp, pl, via, 26);
        snprintf(lab, sizeof lab, "%s%s", METRIC_OPTS[i], i == x->m ? " ✔" : "");
        box_line("%s%s%*s" RST " %5d %8.1f %6d %6d   " GRY "%s" RST,
                 i == x->m ? CYN BOLD : "", lab, 16 - vis_len(lab), "", pl - 2, km, mn, fa, via);
    }
    box_bottom();

    /* ---- traffic report for this route ---- */
    path_totals(x->path, x->len, &km, &mn, &fa);
    delay = mn - free_t;
    for (i = 0; i + 1 < x->len; i++) if (R[adj[x->path[i]][x->path[i + 1]]].traffic) jams++;
    box_top("Traffic on this route");
    if (!delay) box_line(GRN "✔ " RST "All roads on this route are clear.");
    else box_line(YEL "▲ " RST "%d congested road%s add%s " RED BOLD "+%d min" RST " (%d min with no traffic).",
                  jams, jams == 1 ? "" : "s", jams == 1 ? "s" : "", delay, free_t);
    if (x->m == M_TIME) {
        int pp[MAX_LOC], pl;
        best_path(x->s, x->t, M_FREE, pp, &pl);
        if (pl != x->len || memcmp(pp, x->path, sizeof(int) * pl)) {
            char via[80];
            path_totals(pp, pl, &km, &mn, &fa);
            via_text(pp, pl, via, 60);
            box_line(CYN "» " RST "Jams changed the plan! On empty roads Dijkstra would go:");
            box_line("  %s", via);
            box_line("  " GRY "That way is %d min on empty roads, but %d min in today's traffic." RST,
                    path_free_time(pp, pl), mn);
        } else box_line(CYN "» " RST "This is also the fastest route when the roads are empty.");
    }
    box_bottom();
    return 1;
}

static void feat_shortest(void) {
    static const View V[] = { {"Map", route_map_view}, {"Details", shortest_details} };
    for (;;) {
        RouteCtx x;
        screen(CR_SHORTEST);
        intro("Dijkstra's Algorithm", "Settles the nearest place first, then relaxes its roads.",
              "Repeatedly settles the closest unsettled place and relaxes the roads leaving it. "
              "It is correct because road costs are never negative. 'Time' uses live traffic, so "
              "Dijkstra steers around jams. Closed roads are skipped.");
        if (!pick_from_to(&x.s, &x.t)) return;
        if ((x.m = choose_inline("Optimize by", METRIC_OPTS, 3, 1)) < 0) return;
        if (g_trace) {
            double dist[MAX_LOC];
            int par[MAX_LOC];
            section("Dijkstra trace");
            dijkstra(x.s, x.m, dist, par, 1);
            pause_key("See the result");
        }
        if (!best_path(x.s, x.t, x.m, x.path, &x.len)) {
            screen(CR_SHORTEST);
            no_route_box(x.s, x.t);
            if (!again_or_back("Another route")) return;
            continue;
        }
        if (!show_views(CR_SHORTEST, V, 2, &x, "Another route")) return;
    }
}

/* ============================================================================
 * 16. FEATURE: FEWEST STOPS  (BFS)
 * ==========================================================================*/
static int fewest_details(void *c, int page) {
    RouteCtx *x = (RouteCtx *)c;
    char title[128];
    double k1, k2;
    int pp[MAX_LOC], pl, m1, m2, f1, f2;
    (void)page;
    snprintf(title, sizeof title, "%s → %s  ·  only %d road%s", L[x->s].name, L[x->t].name, x->len - 1,
            x->len == 2 ? "" : "s");
    route_card(title, x->path, x->len, -1);
    best_path(x->s, x->t, M_DIST, pp, &pl);
    path_totals(x->path, x->len, &k1, &m1, &f1);
    path_totals(pp, pl, &k2, &m2, &f2);
    box_top("Compared with the shortest-distance route");
    box_line(GRY "%-24s %6s %9s %8s %8s" RST, "", "Roads", "km", "min", "Tk");
    box_line(CYN BOLD "%-24s" RST " %6d %9.1f %8d %8d", "Fewest stops (BFS)", x->len - 1, k1, m1, f1);
    box_line("%-24s %6d %9.1f %8d %8d", "Shortest (Dijkstra)", pl - 1, k2, m2, f2);
    box_sep();
    if (pl == x->len && !memcmp(pp, x->path, sizeof(int) * x->len))
        box_line(GRN "✔ Both agree: this route is the shortest and has the fewest stops." RST);
    else if (pl > x->len)
        box_line(CYN "» " RST "BFS uses %d fewer road%s, but the trip is %.1f km longer.",
                 pl - x->len, pl - x->len == 1 ? "" : "s", k1 - k2);
    else
        box_line(CYN "» " RST "Same number of roads and the same length: two equally good routes.");
    box_bottom();
    return 1;
}

static void feat_fewest(void) {
    static const View V[] = { {"Map", route_map_view}, {"Details", fewest_details} };
    for (;;) {
        RouteCtx x;
        int hops[MAX_LOC], par[MAX_LOC];
        screen(CR_FEWEST);
        intro("Breadth-First Search", "Level by level, so the first route found uses the fewest roads.",
              "Explores the map level by level: first every place 1 road away, then 2 roads away, "
              "and so on. The first time it reaches the destination, it has used the fewest roads. "
              "When two routes have the same number of roads, the shorter one is kept.");
        if (!pick_from_to(&x.s, &x.t)) return;
        if (g_trace) {
            section("BFS trace");
            bfs(x.s, hops, par, 1);
            pause_key("See the result");
        }
        bfs(x.s, hops, par, 0);
        if (hops[x.t] < 0) {
            screen(CR_FEWEST);
            no_route_box(x.s, x.t);
            if (!again_or_back("Another route")) return;
            continue;
        }
        x.m = -1; x.len = 0;
        build_path(par, x.t, x.path, &x.len);
        if (!show_views(CR_FEWEST, V, 2, &x, "Another route")) return;
    }
}

/* ============================================================================
 * 17. FEATURE: ALL POSSIBLE ROUTES  (DFS + backtracking, Merge Sort ranking)
 * ==========================================================================*/
typedef struct { int len; int node[MAX_LOC]; double km; int min, fare; } PathRec;
static PathRec *g_paths;                      /* routes found by the DFS     */
static int g_pcount, g_ptrunc, g_tlines, g_maxlegs, g_rank = M_DIST;
static int g_cur[MAX_LOC], g_curlen, g_onpath[MAX_LOC];

static double path_value(const PathRec *p, int m) { return m == M_DIST ? p->km : m == M_TIME ? p->min : p->fare; }
static int cmp_paths(int a, int b) {
    double d = path_value(&g_paths[a], g_rank) - path_value(&g_paths[b], g_rank);
    if (d < 0) return -1;
    if (d > 0) return 1;
    return g_paths[a].len != g_paths[b].len ? g_paths[a].len - g_paths[b].len : a - b;
}

static void dfs_all(int u, int t) {                      /* recursive DFS */
    int v;
    if (g_pcount >= MAX_PATHS) { g_ptrunc = 1; return; }
    g_onpath[u] = 1;
    g_cur[g_curlen++] = u;
    if (g_trace && g_tlines < 40) { tr("%*s→ %s", (g_curlen - 1) * 2, "", L[u].name); g_tlines++; }
    if (u == t) {
        PathRec *p = &g_paths[g_pcount++];
        p->len = g_curlen;
        memcpy(p->node, g_cur, sizeof(int) * g_curlen);
        path_totals(p->node, p->len, &p->km, &p->min, &p->fare);
        if (g_trace && g_tlines < 40) { tr("%*s" GRN "✔ route #%d found (%.1f km)" RST, g_curlen * 2, "", g_pcount,
                p->km); g_tlines++; }
    } else if (g_curlen - 1 < g_maxlegs) {
        for (v = 0; v < nL; v++)
            if (usable(adj[u][v]) && !g_onpath[v]) dfs_all(v, t);
    }
    g_curlen--;
    g_onpath[u] = 0;                                     /* backtrack */
    if (g_trace && g_tlines < 40 && u != t) { tr("%*s" GRY "← back from %s" RST, g_curlen * 2, "",
            L[u].name); g_tlines++; }
}

static void paths_pager(int s, int t, int *order, int cnt, double ms) {
    const int per = 5;
    int page = 0, pages = (cnt + per - 1) / per, i, k;
    char cmpbuf[32];
    fmt_num(g_comparisons, cmpbuf);
    for (;;) {
        char title[96];
        screen(CR_ALLROUTES);
        printf("  " BOLD "%d" RST " route%s from " GRN BOLD "%s" RST " to " MAG BOLD "%s" RST "%s\n",
               cnt, cnt == 1 ? "" : "s", L[s].name, L[t].name, g_ptrunc ? YEL "  (stopped at the limit)" RST : "");
        printf("  " GRY "DFS took %.2f ms · ranked by %s with Merge Sort (%s comparisons)" RST "\n\n",
               ms, METRIC_NAME[g_rank], cmpbuf);
        snprintf(title, sizeof title, "Ranked by %s  ·  page %d of %d", METRIC_NAME[g_rank], page + 1, pages);
        box_top(title);
        for (i = page * per; i < cnt && i < (page + 1) * per; i++) {
            PathRec *p = &g_paths[order[i]];
            char a[48], b[48], c[48];
            snprintf(a, sizeof a, "%s%.1f km" RST, g_rank == M_DIST ? CYN BOLD : "", p->km);
            snprintf(b, sizeof b, "%s%d min" RST, g_rank == M_TIME ? CYN BOLD : "", p->min);
            snprintf(c, sizeof c, "%sTk %d" RST, g_rank == M_FARE ? CYN BOLD : "", p->fare);
            box_line(KEYBG "%d" RST " %s#%-3d" RST " %s  " GRY "·" RST "  %s  " GRY "·" RST "  %s  " GRY "·  %d stop%s" RST "%s",
                     i - page * per + 1, i == 0 ? GRN BOLD : BOLD, i + 1, a, b, c, p->len - 2, p->len - 2 == 1 ? "" : "s",
                     i == 0 ? GRN "   ★ best" RST : "");
            print_chain(p->node, p->len, NULL);
            if (i + 1 < cnt && i + 1 < (page + 1) * per) box_sep();
        }
        box_bottom();
        hint_bar("←→", "Page", "D/T/F", "Rank by km/time/fare", "1-5", "Show on map", "Esc", "Back", NULL);
        k = wait_key();
        if ((k == K_RIGHT || k == K_DOWN || k == K_PGDN) && page < pages - 1) page++;
        else if ((k == K_LEFT || k == K_UP || k == K_PGUP) && page > 0) page--;
        else if (k == 'd' || k == 'D' || k == 't' || k == 'T' || k == 'f' || k == 'F') {
            g_rank = (tolower(k) == 'd') ? M_DIST : (tolower(k) == 't') ? M_TIME : M_FARE;
            for (i = 0; i < cnt; i++) order[i] = i;
            sort_idx(order, cnt, cmp_paths, S_MERGE);
            fmt_num(g_comparisons, cmpbuf);
            page = 0;
        }
        else if (k >= '1' && k <= '5' && page * per + (k - '1') < cnt) {
            PathRec *p = &g_paths[order[page * per + (k - '1')]];
            MapOpts o;
            char t2[96];
            memset(&o, 0, sizeof o);
            o.path = p->node; o.plen = p->len;
            snprintf(t2, sizeof t2, "Route #%d of %d  ·  ranked by %s", page * per + (k - '0'), cnt,
                    METRIC_NAME[g_rank]);
            screen(CR_ALLROUTES " › Map");
            map_draw(t2, &o);
            map_legend(1);
            route_summary(p->node, p->len);
            printf("\n");
            hint_bar("Enter", "Back to the list", NULL);
            wait_key();
        }
        else if (is_back(k) || k == K_ENTER) return;
    }
}

static void feat_all_routes(void) {
    for (;;) {
        int s, t, mx, i, *order;
        double t0, ms;
        screen(CR_ALLROUTES);
        intro("DFS + Backtracking", "Tries every road, backtracks at dead ends; Merge Sort ranks the routes.",
              "Depth-First Search follows one road at a time and marks each place as 'on the current path'. "
              "At a dead end or at the destination it backtracks and tries the next road. This lists every "
              "simple route. Merge Sort then ranks them.");
        if (!pick_from_to(&s, &t)) return;
        if (!ask_int("Max roads per route " GRY "(Enter = no limit)" RST, 1, nL - 1, 0, 0, &mx)) mx = nL - 1;
        g_paths = (PathRec *)malloc(sizeof(PathRec) * MAX_PATHS);
        if (!g_paths) { msg_err("Out of memory."); pause_key(NULL); return; }
        g_pcount = 0; g_ptrunc = 0; g_tlines = 0; g_curlen = 0; g_maxlegs = mx;
        for (i = 0; i < nL; i++) g_onpath[i] = 0;
        if (g_trace) section("DFS trace (first 40 steps)");
        t0 = now_ms();
        dfs_all(s, t);
        ms = now_ms() - t0;
        if (g_trace) pause_key("See the result");
        if (g_pcount == 0) {
            screen(CR_ALLROUTES);
            no_route_box(s, t);
        } else {
            order = (int *)malloc(sizeof(int) * g_pcount);
            if (order) {
                for (i = 0; i < g_pcount; i++) order[i] = i;
                g_rank = M_DIST;
                sort_idx(order, g_pcount, cmp_paths, S_MERGE);
                paths_pager(s, t, order, g_pcount, ms);
                free(order);
            }
            screen(CR_ALLROUTES);
            msg_info("%d route%s found between %s and %s.", g_pcount, g_pcount == 1 ? "" : "s", L[s].name, L[t].name);
        }
        free(g_paths);
        g_paths = NULL;
        if (!again_or_back("Search again")) return;
    }
}

/* ============================================================================
 * 18. FEATURE: CONNECTIVITY CHECK  (DFS components + reachability)
 * ==========================================================================*/
static int g_comp[MAX_LOC], g_regions;        /* region of every place       */
static const char *REGION_COL[] = { GRN, CYN, MAG, YEL, ORG, BLU, RED };

static void dfs_mark(int u, int c, int depth, int trace) {   /* recursive */
    int v;
    g_comp[u] = c;
    if (trace) tr("%*s%s", depth * 2, "", L[u].name);
    for (v = 0; v < nL; v++)
        if (usable(adj[u][v]) && g_comp[v] < 0) dfs_mark(v, c, depth + 1, trace);
}
static int count_components(int trace) {
    int i, c = 0;
    for (i = 0; i < nL; i++) g_comp[i] = -1;
    for (i = 0; i < nL; i++)
        if (g_comp[i] < 0) {
            if (trace) tr(BOLD "new DFS from %s → region %d" RST, L[i].name, c + 1);
            dfs_mark(i, c++, 1, trace);
        }
    return c;
}
static void dfs_parent(int u, int *seen, int *par) {
    int v;
    seen[u] = 1;
    for (v = 0; v < nL; v++)
        if (usable(adj[u][v]) && !seen[v]) { par[v] = u; dfs_parent(v, seen, par); }
}

static int conn_map_view(void *c, int page) {
    const char *cols[MAX_LOC];
    MapOpts o;
    int i;
    (void)c; (void)page;
    memset(&o, 0, sizeof o);
    for (i = 0; i < nL; i++) cols[i] = REGION_COL[g_comp[i] % COUNT(REGION_COL)];
    o.node_col = cols;
    map_draw(g_regions == 1 ? "All places are connected" : "The network is split into regions", &o);
    map_legend(3);
    if (g_regions == 1) printf("  " GRN BOLD "✔ All %d places can reach each other." RST EOL "\n", nL);
    else printf("  " YEL BOLD "▲ %d separate regions." RST " Places in different colours cannot reach each other." EOL "\n", g_regions);
    return 1;
}

static int conn_details(void *c, int page) {
    static char toks[MAX_LOC][TOK_W];
    int k, i;
    (void)c; (void)page;
    box_top(g_regions == 1 ? "Network status" : "Network is split");
    if (g_regions == 1) {
        box_line(GRN BOLD "✔ All %d locations are connected." RST, nL);
        box_line(GRY "  Every place can reach every other place using open roads." RST);
    } else {
        box_line(YEL BOLD "▲ The network is split into %d separate regions." RST, g_regions);
        box_line(GRY "  Places in different regions cannot reach each other until roads reopen." RST);
    }
    for (k = 0; k < g_regions; k++) {
        int cnt = 0;
        const char *col = REGION_COL[k % COUNT(REGION_COL)];
        for (i = 0; i < nL; i++)
            if (g_comp[i] == k) snprintf(toks[cnt++], TOK_W, "%s%.19s" RST, col, L[i].name);
        box_sep();
        box_line("%s" BOLD "Region %d" RST GRY "  ·  %d place%s" RST, col, k + 1, cnt, cnt == 1 ? "" : "s");
        box_flow(toks, cnt, GRY ", " RST, 2);
    }
    box_bottom();
    return 1;
}

static void reach_check(void) {
    int s, t, i, seen[MAX_LOC], par[MAX_LOC], path[MAX_LOC], len = 0;
    screen(CR_CONNECT " › Can A Reach B?");
    intro("Depth-First Search", "DFS from the first place marks everything it can reach.", NULL);
    if (!pick_from_to(&s, &t)) return;
    for (i = 0; i < nL; i++) { seen[i] = 0; par[i] = -1; }
    dfs_parent(s, seen, par);
    printf("\n");
    if (seen[t]) {
        build_path(par, t, path, &len);
        box_top("Reachable");
        box_line(GRN BOLD "✔ %s can reach %s." RST " A path found by DFS:", L[s].name, L[t].name);
        print_chain(path, len, NULL);
        box_line(GRY "  (DFS finds *a* path, not the shortest. Use Shortest Route for that.)" RST);
    } else {
        box_top("Not reachable");
        box_line(RED BOLD "✖ %s cannot reach %s." RST, L[s].name, L[t].name);
        box_line(GRY "  They are in different regions. Reopen a road to connect them." RST);
    }
    box_bottom();
    pause_key(NULL);
}

static void feat_connectivity(void) {
    static const View V[] = { {"Map", conn_map_view}, {"Regions", conn_details} };
    if (g_trace) {
        screen(CR_CONNECT);
        intro("Depth-First Search", "Each new DFS start finds another island of connected places.",
              "From an unvisited place, DFS follows roads as deep as it can and marks everything it reaches. "
              "Each new start finds another 'island' of connected places. Closed roads are ignored.");
        section("DFS trace");
        count_components(1);
        pause_key("See the result");
    }
    g_regions = count_components(0);
    while (show_views(CR_CONNECT, V, 2, NULL, "Can A reach B?")) reach_check();
}

/* ============================================================================
 * 19. FEATURE: MINIMUM ROAD NETWORK  (Kruskal + Union-Find, Prim)
 * ==========================================================================*/
static int uf_par[MAX_LOC], uf_rank[MAX_LOC];
static int uf_find(int x) { return uf_par[x] == x ? x : (uf_par[x] = uf_find(uf_par[x])); } /* recursion */
static int uf_union(int a, int b) {
    a = uf_find(a); b = uf_find(b);
    if (a == b) return 0;
    if (uf_rank[a] < uf_rank[b]) { int t = a; a = b; b = t; }
    uf_par[b] = a;
    if (uf_rank[a] == uf_rank[b]) uf_rank[a]++;
    return 1;
}

static int kruskal(int m, int *chosen, double *total, int trace) {
    int idx[MAX_ROAD], n = 0, i, cnt = 0;
    for (i = 0; i < nR; i++) if (!R[i].blocked) idx[n++] = i;
    g_sort_metric = m;
    sort_idx(idx, n, cmp_road, S_MERGE);
    if (trace) { char c[32]; fmt_num(g_comparisons,
            c); tr("sorted %d open roads by %s with Merge Sort (%s comparisons)", n, METRIC_NAME[m], c); }
    for (i = 0; i < nL; i++) { uf_par[i] = i; uf_rank[i] = 0; }
    *total = 0;
    for (i = 0; i < n && cnt < nL - 1; i++) {
        int r = idx[i];
        char v[32];
        fmt_metric(road_w(r, m), m, v);
        if (uf_union(R[r].u, R[r].v)) {
            chosen[cnt++] = r;
            *total += road_w(r, m);
            if (trace) tr(GRN "✔ take" RST "  %-16s – %-16s %9s", L[R[r].u].name, L[R[r].v].name, v);
        } else if (trace)
            tr(RED "✖ skip" RST "  %-16s – %-16s %9s  " GRY "(cycle)" RST, L[R[r].u].name, L[R[r].v].name, v);
    }
    return cnt;
}

static int prim(int m, int *chosen, double *total, int *trees, int trace) {
    double key[MAX_LOC];
    int in[MAX_LOC], from[MAX_LOC], cnt = 0, i, v;
    for (i = 0; i < nL; i++) { key[i] = INF; in[i] = 0; from[i] = -1; }
    *total = 0; *trees = 0;
    for (;;) {
        int u = -1;
        for (i = 0; i < nL; i++)
            if (!in[i] && key[i] < INF && (u < 0 || key[i] < key[u])) u = i;
        if (u < 0) {                       /* start a new tree (disconnected map) */
            for (i = 0; i < nL; i++) if (!in[i]) { u = i; break; }
            if (u < 0) break;
            key[u] = 0; from[u] = -1; (*trees)++;
            if (trace) tr(BOLD "start tree at %s" RST, L[u].name);
        }
        in[u] = 1;
        if (from[u] >= 0) {
            int r = adj[from[u]][u];
            char val[32];
            chosen[cnt++] = r;
            *total += road_w(r, m);
            fmt_metric(road_w(r, m), m, val);
            if (trace) tr(GRN "✔ add" RST "   %-16s – %-16s %9s", L[from[u]].name, L[u].name, val);
        }
        for (v = 0; v < nL; v++) {
            int r = adj[u][v];
            if (usable(r) && !in[v] && road_w(r, m) < key[v]) { key[v] = road_w(r, m); from[v] = u; }
        }
    }
    return cnt;
}

/* "Place A – Place B   12.5" in a 36-column table cell */
static void mst_cell(char *out, int r, int m) {
    char pair[64];
    out[0] = 0;
    if (r < 0) return;
    snprintf(pair, sizeof pair, "%s " GRY "–" RST " %s", L[R[r].u].name, L[R[r].v].name);
    if (vis_len(pair) > 31) snprintf(pair, sizeof pair, "%.13s " GRY "–" RST " %.14s", L[R[r].u].name, L[R[r].v].name);
    snprintf(out, 128, "%s%*s %4.*f", pair, 31 - vis_len(pair), "", m == M_DIST ? 1 : 0, road_w(r, m));
}

typedef struct { int m, kc, pc, trees, regions, open; int kr[MAX_LOC], pr[MAX_LOC]; double kt, pt, all; } MstCtx;

static int mst_map_view(void *c, int page) {
    MstCtx *x = (MstCtx *)c;
    static unsigned char hl[MAX_ROAD];
    char title[128], a[32], b[32];
    MapOpts o;
    int i;
    (void)page;
    memset(&o, 0, sizeof o);
    memset(hl, 0, sizeof hl);
    for (i = 0; i < x->kc; i++) hl[x->kr[i]] = 1;
    o.edge_hl = hl;
    fmt_metric(x->kt, x->m, a);
    fmt_metric(x->all, x->m, b);
    snprintf(title, sizeof title, "Minimum spanning tree by %s  ·  %d roads", METRIC_NAME[x->m], x->kc);
    map_draw(title, &o);
    map_legend(2);
    printf("  Keep " CYN BOLD "%d" RST " of %d roads: " BOLD "%s" RST " instead of %s " GRN "(%.0f%% less)" RST "%s" EOL "\n",
           x->kc, x->open, a, b, x->all > 0 ? (1.0 - x->kt / x->all) * 100.0 : 0.0,
           x->regions > 1 ? YEL "  · city is split: a forest" RST : ", all connected.");
    return 1;
}

static int mst_details(void *c, int page) {
    MstCtx *x = (MstCtx *)c;
    char a[32], b[32], title[128], l[128], r[128];
    int i, from, to, rows = x->kc > x->pc ? x->kc : x->pc, pages = page_rows(rows, 18, page, &from, &to);
    int same = x->kc == x->pc && fabs(x->kt - x->pt) < 1e-6;
    fmt_metric(x->kt, x->m, a); fmt_metric(x->pt, x->m, b);
    snprintf(title, sizeof title, "Kruskal vs Prim  ·  %s%s", same ? "✔ same minimum total" : "▲ totals differ",
             x->regions > 1 ? "  ·  spanning forest" : "");
    box_top(title);
    box_line(CYN BOLD "%-36s" RST "  " MAG BOLD "PRIM · grows outward from %s" RST, "KRUSKAL · cheapest roads first",
            L[0].name);
    for (i = from; i < to; i++) {
        mst_cell(l, i < x->kc ? x->kr[i] : -1, x->m);
        mst_cell(r, i < x->pc ? x->pr[i] : -1, x->m);
        box_line("%s%*s  %s", l, 36 - vis_len(l), "", r);
    }
    box_sep();
    snprintf(l, sizeof l, CYN BOLD "Total: %s" RST, a);
    snprintf(r, sizeof r, MAG BOLD "Total: %s" RST, b);
    box_line("%s%*s  %s", l, 36 - vis_len(l), "", r);
    box_bottom();
    return pages;
}

static void feat_mst(void) {
    static const View V[] = { {"Map", mst_map_view}, {"Kruskal vs Prim", mst_details} };
    for (;;) {
        static MstCtx x;
        int i;
        screen(CR_MST);
        intro("Kruskal's + Prim's Algorithm", "The cheapest set of roads that still connects every place.",
              "A minimum spanning tree is the cheapest set of roads that still connects every place, with "
              "no loops. Use it to decide which roads to keep or where to lay cable. Kruskal takes the "
              "cheapest roads that don't form a cycle (Union-Find). Prim grows one tree outward.");
        if ((x.m = choose_inline("Minimize total", METRIC_OPTS, 3, 0)) < 0) return;
        if (g_trace) {
            section("Kruskal trace");
            kruskal(x.m, x.kr, &x.kt, 1);
            section("Prim trace");
            prim(x.m, x.pr, &x.pt, &x.trees, 1);
            pause_key("See the result");
        }
        x.kc = kruskal(x.m, x.kr, &x.kt, 0);
        x.pc = prim(x.m, x.pr, &x.pt, &x.trees, 0);
        x.regions = count_components(0);
        x.all = 0; x.open = 0;
        for (i = 0; i < nR; i++) if (!R[i].blocked) { x.all += road_w(i, x.m); x.open++; }
        if (!show_views(CR_MST, V, 2, &x, "Another metric")) return;
    }
}

/* ============================================================================
 * 20. FEATURE: ERRAND PLANNER  (Topological sort: Kahn/BFS + DFS version)
 * ==========================================================================*/
#define MAX_ERR   12
#define MAX_RULES 40
static const char *DEMO_STOPS[][2] = {
    {"Farmgate", "Collect documents"},   {"Shahbag Museum", "Return library book"},
    {"Motijheel", "Bank deposit"},        {"Dhanmondi Lake", "Morning walk"},
    {"New Market", "Buy groceries"},      {"Sadarghat", "Catch the evening launch"}
};
static const int DEMO_RULES[][2] = { {0, 2}, {1, 2}, {3, 4}, {2, 5}, {4, 5} };   /* a before b */

typedef struct {
    int k, nr, start, bad, flen, sl;
    int stops[MAX_ERR], order[MAX_ERR], dfs[MAX_ERR], rules[MAX_RULES][2], seq[MAX_ERR + 1];
    char labels[MAX_ERR][40];
    int full[ROUTE_MAX];                       /* the whole day as one path */
} ErrCtx;

static int g_dep[MAX_ERR][MAX_ERR], g_tk;      /* rule graph: g_dep[a][b] = a before b */
static int g_tvis[MAX_ERR], g_tord[MAX_ERR], g_tpos;
static void topo_dfs(int u) {                         /* recursive DFS topo sort */
    int v;
    g_tvis[u] = 1;
    for (v = 0; v < g_tk; v++) if (g_dep[u][v] && !g_tvis[v]) topo_dfs(v);
    g_tord[g_tpos--] = u;                             /* post-order, filled from the back */
}

/* Finds one circle among the errands Kahn could not place (left[] = 1).
 * DFS colours: 0 new, 1 on the current path, 2 finished. Meeting a place
 * that is still on the path closes a circle; it is copied from the stack. */
static int g_cstate[MAX_ERR], g_cstack[MAX_ERR], g_csp;
static int find_cycle(int u, const int *left, int *cyc) {   /* recursive */
    int v, n;
    g_cstate[u] = 1;
    g_cstack[g_csp++] = u;
    for (v = 0; v < g_tk; v++) {
        if (!g_dep[u][v] || !left[v]) continue;
        if (g_cstate[v] == 1) {
            int i = 0;
            while (g_cstack[i] != v) i++;
            for (n = 0; i < g_csp; i++) cyc[n++] = g_cstack[i];
            return n;
        }
        if (g_cstate[v] == 0 && (n = find_cycle(v, left, cyc)) > 0) return n;
    }
    g_cstate[u] = 2;
    g_csp--;
    return 0;
}

static int errands_demo(ErrCtx *x) {
    int i;
    x->k = 0; x->nr = 0;
    for (i = 0; i < COUNT(DEMO_STOPS); i++) {
        int id = find_exact(DEMO_STOPS[i][0], 0);
        if (id < 0) {
            msg_err("The demo needs \"%s\", which is not on this map. Reset the demo map in Map Manager.",
                    DEMO_STOPS[i][0]);
            pause_key(NULL);
            return 0;
        }
        x->stops[x->k] = id;
        strcpy(x->labels[x->k++], DEMO_STOPS[i][1]);
    }
    for (i = 0; i < COUNT(DEMO_RULES); i++) { x->rules[x->nr][0] = DEMO_RULES[i][0]; x->rules[x->nr++][1] = DEMO_RULES[i][1]; }
    x->start = find_exact("Mirpur 10", 0);
    return 1;
}

static int errands_custom(ErrCtx *x) {
    int i, j;
    x->k = 0; x->nr = 0;
    section("Step 1 · Places to visit (2–12)");
    for (;;) {
        char lb[32];
        int id, dup = 0;
        snprintf(lb, sizeof lb, "Errand %d at", x->k + 1);
        id = pick_place(lb, -1, -1, x->k >= 2 ? "✔ Done, that's all" : NULL);
        if (id == PICK_NONE) break;
        if (id < 0) return 0;
        for (j = 0; j < x->k; j++) if (x->stops[j] == id) dup = 1;
        if (dup) { msg_warn("%s is already on the list.", L[id].name); continue; }
        x->stops[x->k] = id;
        read_line("  Task there " GRY "(optional)" RST ":", x->labels[x->k], sizeof x->labels[x->k]);
        if (++x->k == MAX_ERR) { msg_info("That's the maximum of %d errands.", MAX_ERR); break; }
    }
    section("Step 2 · Rules  (errand A must happen before errand B)");
    for (i = 0; i < x->k; i++) printf("    " CYN "%2d" RST "  %-" NW "s " GRY "%s" RST "\n", i + 1,
            L[x->stops[i]].name, x->labels[i]);
    printf("\n");
    while (x->nr < MAX_RULES) {
        int a, b, dup = 0;
        char p[128];
        snprintf(p, sizeof p, "Rule %d · first errand no. " GRY "(Enter = done)" RST, x->nr + 1);
        if (!ask_int(p, 1, x->k, 0, 0, &a)) break;
        if (!ask_int("         must happen before errand no.", 1, x->k, 0, 0, &b)) break;
        if (a == b) { msg_err("An errand cannot come before itself."); continue; }
        for (j = 0; j < x->nr; j++) if (x->rules[j][0] == a - 1 && x->rules[j][1] == b - 1) dup = 1;
        if (dup) { msg_warn("That rule already exists."); continue; }
        x->rules[x->nr][0] = a - 1; x->rules[x->nr++][1] = b - 1;
        msg_ok("%s  →  %s", L[x->stops[a - 1]].name, L[x->stops[b - 1]].name);
    }
    x->start = pick_place("Where does your day start?", -1, -1, "At the first errand");
    if (x->start < 0) x->start = -1;
    return 1;
}

/* Kahn's algorithm: repeatedly take an errand that nothing is waiting on.
 * Fills x->order and indeg[]; returns how many errands could be placed.   */
static int kahn(ErrCtx *x, int *indeg) {
    int q[MAX_ERR], h = 0, t = 0, i, j, cnt = 0;
    g_tk = x->k;
    for (i = 0; i < x->k; i++) { indeg[i] = 0; for (j = 0; j < x->k; j++) g_dep[i][j] = 0; }
    for (i = 0; i < x->nr; i++)
        if (!g_dep[x->rules[i][0]][x->rules[i][1]]) { g_dep[x->rules[i][0]][x->rules[i][1]] = 1; indeg[x->rules[i][1]]++; }
    if (g_trace) {
        section("Kahn's algorithm trace");
        for (i = 0; i < x->k; i++) tr("in-degree(%s) = %d", L[x->stops[i]].name, indeg[i]);
    }
    for (i = 0; i < x->k; i++) if (indeg[i] == 0) q[t++] = i;
    while (h < t) {
        int u = q[h++];
        x->order[cnt++] = u;
        if (g_trace) tr(BOLD "take %s" RST " (no errands left before it)", L[x->stops[u]].name);
        for (j = 0; j < x->k; j++)
            if (g_dep[u][j] && --indeg[j] == 0) {
                q[t++] = j;
                if (g_trace) tr("    %s is now unlocked", L[x->stops[j]].name);
            }
    }
    return cnt;
}

static void show_cycle(const ErrCtx *x, const int *indeg) {
    static char toks[MAX_ERR + 1][TOK_W];
    int left[MAX_ERR], cyc[MAX_ERR], incyc[MAX_ERR], cl = 0, c = 0, i;
    for (i = 0; i < x->k; i++) { left[i] = indeg[i] > 0; incyc[i] = 0; g_cstate[i] = 0; }
    for (i = 0; i < x->k && !cl; i++) if (left[i] && !g_cstate[i]) { g_csp = 0; cl = find_cycle(i, left, cyc); }
    for (i = 0; i < cl; i++) { incyc[cyc[i]] = 1; snprintf(toks[c++], TOK_W, RED BOLD "%s" RST,
            L[x->stops[cyc[i]]].name); }
    if (cl) snprintf(toks[c++], TOK_W, RED BOLD "%s" RST, L[x->stops[cyc[0]]].name);   /* back to the start */
    box_top("Impossible plan");
    box_line(RED BOLD "✖ These rules go in a circle, so no order can respect them all:" RST);
    box_flow(toks, c, GRY " → " RST, 2);
    for (c = 0, i = 0; i < x->k; i++) if (left[i] && !incyc[i]) snprintf(toks[c++], TOK_W, YEL "%s" RST,
            L[x->stops[i]].name);
    if (c) {
        box_line(GRY "  Also stuck, because they wait for an errand in the circle:" RST);
        box_flow(toks, c, GRY ", " RST, 4);
    }
    box_line(GRY "  Remove one rule in the circle and try again." RST);
    box_bottom();
}

/* DFS order for comparison, then the day's driving route between stops */
static void plan_day(ErrCtx *x) {
    int i, j;
    for (i = 0; i < x->k; i++) g_tvis[i] = 0;
    g_tpos = x->k - 1;
    for (i = 0; i < x->k; i++) if (!g_tvis[i]) topo_dfs(i);
    for (i = 0; i < x->k; i++) x->dfs[i] = g_tord[i];
    x->sl = 0; x->flen = 0; x->bad = 0;
    if (x->start >= 0 && x->start != x->stops[x->order[0]]) x->seq[x->sl++] = x->start;
    for (i = 0; i < x->k; i++) x->seq[x->sl++] = x->stops[x->order[i]];
    x->full[x->flen++] = x->seq[0];
    for (i = 0; i + 1 < x->sl; i++) {
        int p[MAX_LOC], pl;
        if (!best_path(x->seq[i], x->seq[i + 1], M_TIME, p,
                &pl)) { x->bad = 1; x->full[x->flen++] = x->seq[i + 1]; continue; }
        for (j = 1; j < pl && x->flen < ROUTE_MAX; j++) x->full[x->flen++] = p[j];
    }
}

static int errand_map_view(void *c, int page) {
    ErrCtx *x = (ErrCtx *)c;
    char marks[MAX_LOC];
    MapOpts o;
    int i;
    (void)page;
    memset(&o, 0, sizeof o);
    memset(marks, 0, sizeof marks);
    for (i = 0; i < x->k; i++) marks[x->stops[x->order[i]]] = (char)(i < 9 ? '1' + i : 'A' + i - 9);
    o.path = x->full; o.plen = x->flen; o.marks = marks;
    map_draw("Your errand day  ·  numbers show the visiting order", &o);
    map_legend(1);
    if (x->bad) printf("  " YEL "▲ Some legs have no open route (closed roads)." RST EOL "\n");
    else {
        double km; int mn, fa;
        path_totals(x->full, x->flen, &km, &mn, &fa);
        printf("  Whole day: " BOLD "%.1f km" RST GRY " · " RST BOLD "%d min" RST " driving in today's traffic" GRY " · " RST "Tk %d" EOL "\n", km, mn, fa);
    }
    return 1;
}

static int errand_order_view(void *c, int page) {
    ErrCtx *x = (ErrCtx *)c;
    static char toks[MAX_RULES][TOK_W];
    int i;
    (void)page;
    box_top("Your errand order  (Kahn's algorithm)");
    for (i = 0; i < x->k; i++)
        box_line(CYN BOLD "%2d" RST "  %-" NW "s " GRY "%s" RST, i + 1, L[x->stops[x->order[i]]].name,
                x->labels[x->order[i]]);
    box_sep();
    box_line(GRY "Rules respected:" RST);
    for (i = 0; i < x->nr; i++)
        snprintf(toks[i], TOK_W, GRN "✔ " RST "%s → %s", L[x->stops[x->rules[i][0]]].name,
                L[x->stops[x->rules[i][1]]].name);
    if (x->nr) box_flow(toks, x->nr, "   ", 2);
    else box_line("  " GRY "(no rules - any order works)" RST);
    box_line(GRY "Another valid order (DFS-based topological sort):" RST);
    for (i = 0; i < x->k; i++) snprintf(toks[i], TOK_W, "%s", L[x->stops[x->dfs[i]]].name);
    box_flow(toks, x->k, GRY " → " RST, 2);
    box_bottom();
    return 1;
}

static int errand_drive_view(void *c, int page) {
    ErrCtx *x = (ErrCtx *)c;
    int i, totm = 0, totf = 0;
    double totk = 0;
    (void)page;
    box_top("Driving plan  (Dijkstra by live time between stops)");
    box_line(GRY "%-3s %-" NW "s   %-" NW "s %7s %6s %6s" RST, "", "From", "To", "km", "min", "Tk");
    for (i = 0; i + 1 < x->sl; i++) {
        double km;
        int p[MAX_LOC], pl, mn, fa;
        if (!best_path(x->seq[i], x->seq[i + 1], M_TIME, p, &pl)) {
            box_line("%2d. %-" NW "." NW "s → %-" NW "." NW "s " RED "no open route" RST, i + 1, L[x->seq[i]].name,
                    L[x->seq[i + 1]].name);
            continue;
        }
        path_totals(p, pl, &km, &mn, &fa);
        totk += km; totm += mn; totf += fa;
        box_line("%2d. %-" NW "." NW "s → %-" NW "." NW "s %7.1f %6d %6d", i + 1, L[x->seq[i]].name,
                L[x->seq[i + 1]].name, km, mn, fa);
    }
    box_sep();
    box_line(BOLD "%-45s %7.1f %6d %6d" RST, "    Whole day", totk, totm, totf);
    if (x->bad) box_line(YEL "▲ Some legs have no open route. Check the City Map for closures." RST);
    box_bottom();
    return 1;
}

static void feat_errands(void) {
    static const char *modes[] = { "Demo plan", "Build my own" };
    static const View V[] = { {"Map", errand_map_view}, {"Order", errand_order_view}, {"Driving plan", errand_drive_view} };
    static ErrCtx x;
    for (;;) {
        int mode, indeg[MAX_ERR];
        screen(CR_ERRANDS);
        intro("Topological Sort", "Orders errands so every \"A before B\" rule is respected.",
              "Some errands must happen before others (\"collect documents before going to the bank\"). "
              "These rules form a directed acyclic graph. Kahn's algorithm (BFS on in-degrees) finds an order "
              "that respects every rule, or detects rules that go in a circle.");
        if ((mode = choose_inline("Plan", modes, 2, 0)) < 0) return;
        if (!(mode == 0 ? errands_demo(&x) : errands_custom(&x))) return;
        if (kahn(&x, indeg) < x.k) {
            if (g_trace) pause_key("See the result");
            screen(CR_ERRANDS);
            show_cycle(&x, indeg);
            if (!again_or_back("Plan again")) return;
            continue;
        }
        if (g_trace) pause_key("See the result");
        plan_day(&x);
        if (!show_views(CR_ERRANDS, V, 3, &x, "Plan again")) return;
    }
}

/* ============================================================================
 * 21. FEATURE: BUDGET TOUR PLANNER  (0/1 knapsack DP + fractional greedy)
 * ==========================================================================*/
static int cmp_ratio(int a, int b) {
    double ra = (double)L[a].rating / L[a].visit, rb = (double)L[b].rating / L[b].visit;
    return ra > rb ? -1 : ra < rb ? 1 : a - b;
}

/* 0/1 knapsack, bottom-up DP: value = rating, weight = visit minutes.
 * Sets take[place] = 1 for the chosen spots; returns the best rating.     */
static int knapsack01(const int *spots, int k, int B, int *take, int *used) {
    int i, c, best;
    int *dp = (int *)malloc(sizeof(int) * (k + 1) * (B + 1));
    if (!dp) return -1;
#define DP(i, c) dp[(i) * (B + 1) + (c)]
    for (c = 0; c <= B; c++) DP(0, c) = 0;
    for (i = 1; i <= k; i++) {
        int w = L[spots[i - 1]].visit, v = L[spots[i - 1]].rating;
        for (c = 0; c <= B; c++) {
            DP(i, c) = DP(i - 1, c);                                 /* skip it  */
            if (w <= c && DP(i - 1, c - w) + v > DP(i, c)) DP(i, c) = DP(i - 1, c - w) + v;  /* take it */
        }
    }
    *used = 0;
    for (i = k, c = B; i >= 1; i--)                                  /* walk back */
        if (DP(i, c) != DP(i - 1,
                c)) { take[spots[i - 1]] = 1; c -= L[spots[i - 1]].visit; *used += L[spots[i - 1]].visit; }
    if (g_trace) {
        int cols = B < 8 ? B : 8, j;
        char line[512], cell[32];
        section("0/1 knapsack DP table: best rating for sampled budgets");
        strcpy(line, "               ");
        for (j = 1; j <= cols; j++) { snprintf(cell, sizeof cell, "%6d", B * j / cols); strcat(line, cell); }
        tr(GRY "%s  (minutes)" RST, line);
        for (i = 0; i <= k; i++) {
            snprintf(line, sizeof line, "%-14.14s ", i ? L[spots[i - 1]].name : "(none)");
            for (j = 1; j <= cols; j++) { snprintf(cell, sizeof cell, "%6d", DP(i, B * j / cols)); strcat(line, cell); }
            tr("%s", line);
        }
    }
    best = DP(k, B);
#undef DP
    free(dp);
    return best;
}

/* a share as a percentage: "62.5%" when it has a fraction, "50%" when whole */
static void fmt_pct(char *out, size_t n, double share) {
    double p = share * 100.0;
    if (fabs(p - floor(p + 0.5)) < 0.05) snprintf(out, n, "%.0f%%", floor(p + 0.5));
    else snprintf(out, n, "%.1f%%", p);
}

/* fractional knapsack: greedy by rating per minute (spots sorted by Quick Sort) */
static double knapsack_frac(int *order, int k, int B, double *frac, double *used) {
    int i;
    double remain = B, val = 0;
    sort_idx(order, k, cmp_ratio, S_QUICK);
    for (i = 0; i < k; i++) {
        int s = order[i];
        frac[s] = remain >= L[s].visit ? 1.0 : remain / L[s].visit;
        remain -= frac[s] * L[s].visit;
        val += frac[s] * L[s].rating;
        if (g_trace && i == 0) section("Fractional knapsack: greedy by rating per minute");
        if (g_trace) {
            char pc[16];
            fmt_pct(pc, sizeof pc, frac[s]);
            tr("%-16s ratio %.3f → take %5s", L[s].name, (double)L[s].rating / L[s].visit, pc);
        }
    }
    *used = B - remain;
    return val;
}

static void feat_tour(void) {
    for (;;) {
        int spots[MAX_LOC], order[MAX_LOC], take[MAX_LOC], k = 0, i, B, used, val;
        double frac[MAX_LOC], fused, fval;
        char st[256], br[512], title[96];
        screen(CR_TOUR);
        intro("0/1 + Fractional Knapsack", "Best tourist spots for your time: rating = value, visit = weight.",
              "Each tourist spot has a rating (value) and a visit time (weight). 0/1 Knapsack uses dynamic "
              "programming to choose whole visits with the best total rating that fit your time. Fractional "
              "Knapsack is greedy by rating per hour and allows partial visits.");
        for (i = 0; i < nL; i++) { take[i] = 0; frac[i] = 0; if (L[i].rating > 0 && L[i].visit > 0) spots[k++] = i; }
        if (k == 0) { msg_warn("This map has no tourist spots. Give a place a rating in Map Manager."); pause_key(NULL); return; }
        for (i = 0, used = 0; i < k; i++) used += L[spots[i]].visit;
        msg_info("%d tourist spots on this map, %d min to visit them all.", k, used);
        if (!ask_int("Your time budget in minutes", 15, 1440, 1, 240, &B)) return;
        if ((val = knapsack01(spots, k, B, take, &used)) < 0) { msg_err("Out of memory."); pause_key(NULL); return; }
        for (i = 0; i < k; i++) order[i] = spots[i];
        fval = knapsack_frac(order, k, B, frac, &fused);
        if (g_trace) pause_key("See the result");

        screen(CR_TOUR);
        snprintf(title, sizeof title, "Best visits for %d min  ·  sorted by rating per hour", B);
        box_top(title);
        box_line(GRY "%-" NW "s %-10s %8s %6s   %-12s   %s" RST, "Spot", "Rating", "Visit", "/hour", "0/1 (whole)",
                "Fractional");
        for (i = 0; i < k; i++) {
            int s = order[i];
            char f[64];
            stars(L[s].rating, st);
            if (frac[s] > 0.999) snprintf(f, sizeof f, GRN "100%%" RST);
            else if (frac[s] > 1e-9) {
                char pc[16];
                fmt_pct(pc, sizeof pc, frac[s]);
                snprintf(f, sizeof f, YEL "%5s" RST GRY " %.0fm" RST, pc, frac[s] * L[s].visit);
            }
            else snprintf(f, sizeof f, GRY "   —" RST);
            box_line("%-" NW "s %s %4d min %6.1f   %s   %s", L[s].name, st, L[s].visit, L[s].rating * 60.0 / L[s].visit,
                     take[s] ? GRN "✔ visit     " RST : GRY "· skip      " RST, f);
        }
        box_sep();
        bar(br, (double)used / B, 24, GRN);
        box_line(GRN BOLD "0/1       " RST " %s " BOLD "%4d" RST " / %d min   rating " GRN BOLD "%d" RST, br, used,
                B, val);
        bar(br, fused / B, 24, YEL);
        box_line(YEL BOLD "Fractional" RST " %s " BOLD "%4.0f" RST " / %d min   rating " YEL BOLD "%.2f" RST, br,
                fused, B, fval);
        box_bottom();
        if (fused < B - 1e-9)                      /* time left over: every spot was taken whole */
            msg_info("Your budget fits every spot, so both methods visit them all (rating %d).", val);
        else if (fval - val < 1e-9)
            msg_info("Both score %d: whole visits already reach the best rating possible.", val);
        else
            msg_info("Fractional %.2f > 0/1 %d: partial visits squeeze in extra rating.", fval, val);
        if (!again_or_back("Try another budget")) return;
    }
}

/* ============================================================================
 * 22. FEATURE: FARE & PAYMENT  (coin change DP, 0/1 subset-sum knapsack)
 * ==========================================================================*/
static const int DENOMS[] = { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000 };
#define ND COUNT(DENOMS)
static int g_wallet[24];                      /* notes typed in, for cmp_wallet */
static int cmp_wallet(int a, int b) { return g_wallet[b] - g_wallet[a]; }

static void chip(char *out, int d, int cnt) {
    if (cnt > 1) snprintf(out, TOK_W, CHIPBG " Tk %d " RST GRY " ×%d" RST, d, cnt);
    else         snprintf(out, TOK_W, CHIPBG " Tk %d " RST, d);
}

/* the fare: from a cheapest route (Dijkstra by fare) or typed in; 0 = cancel */
static int fare_amount(int *F) {
    static const char *src[] = { "Route fare", "Enter amount" };
    int mode = choose_inline("Fare from", src, 2, 0);
    if (mode < 0) return 0;
    if (mode == 0) {
        int s, t, p[MAX_LOC], pl;
        double km; int mn;
        if (!pick_from_to(&s, &t)) return 0;
        if (!best_path(s, t, M_FARE, p, &pl)) { no_route_box(s, t); *F = -1; return 1; }
        path_totals(p, pl, &km, &mn, F);
        msg_ok("Cheapest fare %s → %s is " BOLD "Tk %d" RST " (%d road%s, found with Dijkstra)",
               L[s].name, L[t].name, *F, pl - 1, pl == 2 ? "" : "s");
        return 1;
    }
    return ask_int("Fare amount in Tk", 1, 10000, 0, 0, F);
}

/* unbounded coin change: fewest notes (min DP) and number of ways (count DP) */
static int coin_change(int F) {
    static char toks[ND][TOK_W];
    int *best = (int *)malloc(sizeof(int) * (F + 1)), *last = (int *)malloc(sizeof(int) * (F + 1));
    unsigned long long *ways = (unsigned long long *)malloc(sizeof(unsigned long long) * (F + 1));
    int a, i, cnt[ND], notes = 0, nt = 0;
    char num[40];
    if (!best || !last || !ways) { free(best); free(last); free(ways); return 0; }
    best[0] = 0;
    for (a = 1; a <= F; a++) {                     /* fewest notes */
        best[a] = 1000000000; last[a] = 0;
        for (i = 0; i < ND; i++)
            if (DENOMS[i] <= a && best[a - DENOMS[i]] + 1 < best[a]) { best[a] = best[a - DENOMS[i]] + 1; last[a] = DENOMS[i]; }
    }
    for (a = 0; a <= F; a++) ways[a] = (a == 0);
    for (i = 0; i < ND; i++)                        /* number of ways */
        for (a = DENOMS[i]; a <= F; a++) ways[a] += ways[a - DENOMS[i]];
    if (g_trace) {
        section("DP: fewest notes for every amount");
        for (a = 0; a <= F && a < 120; a += 10) {
            char line[256] = "", cell[16];
            int b;
            for (b = a; b < a + 10 && b <= F; b++) { snprintf(cell, sizeof cell, "%4d", best[b]); strcat(line, cell); }
            tr("Tk %3d–%-3d:%s", a, a + 9, line);
        }
        if (F >= 120) tr("… (%d more amounts)", F - 119);
        tr("best[%d] = %d", F, best[F]);
    }
    for (i = 0; i < ND; i++) cnt[i] = 0;
    for (a = F; a > 0; a -= last[a]) for (i = 0; i < ND; i++) if (DENOMS[i] == last[a]) cnt[i]++;
    for (i = ND - 1; i >= 0; i--) if (cnt[i]) { chip(toks[nt++], DENOMS[i], cnt[i]); notes += cnt[i]; }
    fmt_num(ways[F], num);
    printf("\n");
    box_top("Fewest notes  (unbounded coin change)");
    box_line("Fare " BOLD "Tk %d" RST "  →  " GRN BOLD "%d" RST " note%s/coin%s:", F, notes, notes == 1 ? "" : "s",
            notes == 1 ? "" : "s");
    box_flow(toks, nt, "  ", 2);
    box_line(GRY "There are " RST BOLD "%s" RST GRY " different ways to pay Tk %d with unlimited notes." RST, num, F);
    box_bottom();
    free(best); free(last); free(ways);
    return 1;
}

/* 0/1 knapsack (subset sum): fewest notes from the wallet that pay at least F */
static void pay_from_wallet(int F) {
    static char toks[24][TOK_W];
    char buf[256], *tk;
    int n = 0, S = 0, pay, s, i, nt, *dp, use[24], idx[24];
    const int BIG = 1000000000;
    printf("\n");
    msg_info("Now pay from your own wallet: each note can be used only once.");
    read_line("Notes in your wallet " GRY "(e.g. 100 50 20 10 5 2 · Enter = skip)" RST ":", buf, sizeof buf);
    for (tk = strtok(buf, " ,"); tk; tk = strtok(NULL, " ,")) {
        int v = atoi(tk);
        if (!is_number(tk) || v < 1 || v > 1000) { msg_err("\"%s\" is not a valid note (1–1000).", tk); return; }
        if (n == 20) { msg_warn("Only the first 20 notes are used."); break; }
        g_wallet[n++] = v; S += v;
    }
    if (!n) return;
    box_top("Paying from your wallet  (0/1 knapsack)");
    if (S < F) {
        box_line(RED BOLD "✖ Not enough money." RST " Your wallet has Tk %d, so you are Tk %d short.", S, F - S);
        box_bottom();
        return;
    }
    dp = (int *)malloc(sizeof(int) * (n + 1) * (S + 1));
    if (!dp) { box_line(RED "Out of memory." RST); box_bottom(); return; }
#define W(i, s) dp[(i) * (S + 1) + (s)]
    for (s = 0; s <= S; s++) W(0, s) = s ? BIG : 0;          /* W = fewest notes making s */
    for (i = 1; i <= n; i++)
        for (s = 0; s <= S; s++) {
            W(i, s) = W(i - 1, s);
            if (s >= g_wallet[i - 1] && W(i - 1, s - g_wallet[i - 1]) + 1 < W(i, s))
                W(i, s) = W(i - 1, s - g_wallet[i - 1]) + 1;
        }
    for (pay = F; pay <= S && W(n, pay) >= BIG; pay++) {}   /* smallest payable amount ≥ F */
    for (i = 0; i < n; i++) use[i] = 0;
    for (i = n, s = pay; i >= 1; i--)
        if (W(i, s) != W(i - 1, s)) { use[i - 1] = 1; s -= g_wallet[i - 1]; }
#undef W
    free(dp);
    for (i = 0; i < n; i++) idx[i] = i;
    sort_idx(idx, n, cmp_wallet, S_INSERTION);
    if (pay == F) box_line(GRN BOLD "✔ Exact payment possible." RST " Hand over:");
    else box_line(YEL BOLD "▲ Tk %d can't be paid exactly." RST " Pay " BOLD "Tk %d" RST " and get " BOLD "Tk %d" RST " change:", F, pay, pay - F);
    for (nt = 0, i = 0; i < n; i++) if (use[idx[i]]) chip(toks[nt++], g_wallet[idx[i]], 1);
    box_flow(toks, nt, " ", 2);
    for (nt = 0, i = 0; i < n; i++) if (!use[idx[i]]) snprintf(toks[nt++], TOK_W, GRY "Tk %d" RST, g_wallet[idx[i]]);
    box_line(GRY "Left in your wallet:" RST);
    if (nt) box_flow(toks, nt, GRY ", " RST, 2);
    else box_line(GRY "  (nothing)" RST);
    box_bottom();
}

static void feat_fare(void) {
    for (;;) {
        int F = 0;
        screen(CR_FARE);
        intro("Coin Change (DP)", "Fewest notes for a fare, then which notes to hand over (0/1).",
              "Unbounded coin change finds the fewest Bangladeshi notes and coins for a fare and counts the ways to pay. "
              "With a real wallet each note can be used only once, so it becomes a 0/1 knapsack (subset-sum) problem.");
        if (!fare_amount(&F)) return;
        if (F == 0) msg_info("This trip is free. Nothing to pay!");
        else if (F > 0) {
            if (!coin_change(F)) msg_err("Out of memory.");
            else pay_from_wallet(F);
        }
        if (!again_or_back("Another fare")) return;
    }
}

/* ============================================================================
 * 23. FEATURE: ROUTE ANALYSIS  (LCS of two routes, LIS / LDS / LNDS / LNIS)
 * ==========================================================================*/
static int seq_ok(int a, int b, int mode) {
    switch (mode) {
        case 0:  return a < b;    /* LIS  : strictly increasing   */
        case 1:  return a > b;    /* LDS  : strictly decreasing   */
        case 2:  return a <= b;   /* LNDS : non-decreasing        */
        default: return a >= b;   /* LNIS : non-increasing        */
    }
}
/* O(n²) DP: len[i] = longest valid subsequence ending at i; out = indices  */
static int longest_seq(const int *a, int n, int mode, int *out, int trace) {
    int len[MAX_LOC], prv[MAX_LOC], best = 0, bi = 0, i, j, k;
    for (i = 0; i < n; i++) {
        len[i] = 1; prv[i] = -1;
        for (j = 0; j < i; j++)
            if (seq_ok(a[j], a[i], mode) && len[j] + 1 > len[i]) { len[i] = len[j] + 1; prv[i] = j; }
        if (len[i] > best) { best = len[i]; bi = i; }
    }
    if (trace) {
        char line[512] = "", cell[16];
        for (i = 0; i < n; i++) { snprintf(cell, sizeof cell, "%3d", len[i]); cat_bounded(line, sizeof line, cell); }
        tr("len[] = %s", line);
    }
    k = best;
    for (i = bi; i >= 0; i = prv[i]) out[--k] = i;
    return best;
}

static void elevation_chart(const int *p, int len) {
    int e[MAX_LOC], h[MAX_LOC], mx = -1000000, mn = 1000000, base, i, row, cw, shown = len;
    static char toks[MAX_LOC][TOK_W];
    const int H = 7;
    for (i = 0; i < len; i++) { e[i] = L[p[i]].elev; if (e[i] > mx) mx = e[i]; if (e[i] < mn) mn = e[i]; }
    cw = 64 / len;
    if (cw > 6) cw = 6;
    if (cw < 2) { cw = 2; shown = 32; }
    base = mn < 0 ? mn : 0;
    for (i = 0; i < len; i++) {
        h[i] = mx > base ? (int)((double)(e[i] - base) * H / (mx - base) + 0.5) : H;
        if (h[i] < 1) h[i] = 1;
    }
    for (row = H + 1; row >= 1; row--) {
        char line[2048];
        if (row == H) snprintf(line, sizeof line, GRY "%4d ┤" RST, mx);
        else if (row == 1) snprintf(line, sizeof line, GRY "%4d ┤" RST, base);
        else snprintf(line, sizeof line, GRY "     │" RST);
        for (i = 0; i < shown; i++) {
            char cell[128];
            if (h[i] >= row) {
                const char *col = i == 0 ? CYN : e[i] > e[i - 1] ? GRN : e[i] < e[i - 1] ? RED : YEL;
                int b;
                strcpy(cell, col);
                for (b = 0; b < cw - 1; b++) strcat(cell, "█");
                strcat(cell, RST " ");
            } else if (h[i] == row - 1 && cw >= 3) {
                snprintf(cell, sizeof cell, GRY "%-*d" RST, cw, e[i]);
            } else snprintf(cell, sizeof cell, "%*s", cw, "");
            cat_bounded(line, sizeof line, cell);
        }
        box_line("%s", line);
    }
    {
        char line[2048] = GRY "     └", cell[32];
        for (i = 0; i < shown * cw; i++) cat_bounded(line, sizeof line, "─");
        box_line("%s" RST, line);
        strcpy(line, "      ");
        for (i = 0; i < shown; i++) { snprintf(cell, sizeof cell, BOLD "%-*d" RST, cw, i + 1); cat_bounded(line,
                sizeof line, cell); }
        box_line("%s", line);
    }
    box_line(GRY "metres   " GRN "█" GRY " climb   " RED "█" GRY " descent   " YEL "█" GRY " flat   " CYN "█" GRY " start" RST);
    for (i = 0; i < shown; i++) snprintf(toks[i], TOK_W, BOLD "%d" RST " %s", i + 1, L[p[i]].name);
    box_flow(toks, shown, GRY "  ·  " RST, 0);
}

typedef struct { int c, la, lb, lc; int A[MAX_LOC], B[MAX_LOC], common[MAX_LOC], mark[MAX_LOC], elev[MAX_LOC]; } AnaCtx;
static const char *ANA_OPTS[] = { "Fewest stops", "Quickest", "Cheapest" };

static int ana_compare_view(void *c, int page) {
    AnaCtx *x = (AnaCtx *)c;
    static char toks[MAX_LOC][TOK_W];
    double km; int mn, fa, i;
    (void)page;
    box_top("Route comparison  ·  Longest Common Subsequence");
    path_totals(x->A, x->la, &km, &mn, &fa);
    box_line(CYN BOLD "A · Shortest distance" RST GRY "   %.1f km · %d min · Tk %d · %d stops" RST, km, mn, fa,
            x->la - 2);
    print_chain(x->A, x->la, x->mark);
    box_sep();
    path_totals(x->B, x->lb, &km, &mn, &fa);
    box_line(MAG BOLD "B · %s" RST GRY "   %.1f km · %d min · Tk %d · %d stops" RST, ANA_OPTS[x->c], km, mn, fa,
            x->lb - 2);
    print_chain(x->B, x->lb, x->mark);
    box_sep();
    box_line("Shared stops in the same order: " YEL BOLD "%d" RST "   ·   similarity " BOLD "%.0f%%" RST,
             x->lc, 200.0 * x->lc / (x->la + x->lb));
    for (i = 0; i < x->lc; i++) snprintf(toks[i], TOK_W, YEL "%s" RST, L[x->common[i]].name);
    box_flow(toks, x->lc, GRY " → " RST, 2);
    if (x->lc == x->la && x->la == x->lb) box_line(GRN "✔ Both criteria choose exactly the same route." RST);
    box_bottom();
    return 1;
}
static int ana_elevation_view(void *c, int page) {
    AnaCtx *x = (AnaCtx *)c;
    (void)page;
    box_top("Elevation profile of route A");
    elevation_chart(x->A, x->la);
    box_bottom();
    return 1;
}
static int ana_terrain_view(void *c, int page) {
    static const char *SEQ_TITLE[] = { "LIS  · longest climb", "LDS  · longest descent",
                                       "LNDS · never goes down", "LNIS · never goes up" };
    static const char *SEQ_ARROW[] = { " ↗ ", " ↘ ", " ↗ ", " ↘ " };
    static char toks[MAX_LOC][TOK_W];
    AnaCtx *x = (AnaCtx *)c;
    int mode, i, out[MAX_LOC];
    (void)page;
    box_top("Terrain patterns of route A  ·  LIS family (stops may be skipped)");
    for (mode = 0; mode < 4; mode++) {
        int n = longest_seq(x->elev, x->la, mode, out, 0);
        if (mode) box_sep();
        box_line(BOLD "%-24s" RST GRY "%d of %d stops" RST, SEQ_TITLE[mode], n, x->la);
        for (i = 0; i < n; i++) snprintf(toks[i], TOK_W, "%s " GRY "%dm" RST, L[x->A[out[i]]].name, x->elev[out[i]]);
        box_flow(toks, n, SEQ_ARROW[mode], 3);
    }
    box_bottom();
    return 1;
}

static void feat_analysis(void) {
    static const View V[] = { {"Compare", ana_compare_view}, {"Elevation", ana_elevation_view}, {"Terrain", ana_terrain_view} };
    static AnaCtx x;
    for (;;) {
        int s, t, i, mode, par[MAX_LOC], hops[MAX_LOC], out[MAX_LOC];
        screen(CR_ANALYSIS);
        intro("LCS + LIS / LDS / LNDS / LNIS", "Compare two routes, then study the climbs and descents.",
              "Longest Common Subsequence compares the shortest route with another route and finds the stops they "
              "share in the same order. The LIS family then studies the elevation profile of the trip: the "
              "longest climb, the longest descent, and the longest stretches that never go down or never go up.");
        if (!pick_from_to(&s, &t)) return;
        if ((x.c = choose_inline("Compare with", ANA_OPTS, 3, 0)) < 0) return;
        if (!best_path(s, t, M_DIST, x.A, &x.la)) {
            screen(CR_ANALYSIS);
            no_route_box(s, t);
            if (!again_or_back("Try again")) return;
            continue;
        }
        x.lb = 0;
        if (x.c == 0) { bfs(s, hops, par, 0); build_path(par, t, x.B, &x.lb); }
        else best_path(s, t, x.c == 1 ? M_TIME : M_FARE, x.B, &x.lb);
        x.lc = lcs_int(x.A, x.la, x.B, x.lb, x.common);
        for (i = 0; i < nL; i++) x.mark[i] = 0;
        for (i = 0; i < x.lc; i++) x.mark[x.common[i]] = 1;
        for (i = 0; i < x.la; i++) x.elev[i] = L[x.A[i]].elev;
        if (g_trace) {
            section("LCS of the two routes");
            tr("DP table %d × %d, LCS length = %d", x.la + 1, x.lb + 1, x.lc);
            section("LIS-family DP on elevations");
            for (mode = 0; mode < 4; mode++) { tr("mode %d", mode); longest_seq(x.elev, x.la, mode, out, 1); }
            pause_key("See the result");
        }
        if (!show_views(CR_ANALYSIS, V, 3, &x, "Another trip")) return;
    }
}

/* ============================================================================
 * 24. MAP MANAGER  (listings with selectable sort, search, add / remove, file)
 * ==========================================================================*/
typedef struct { int idx[MAX_LOC]; int key, alg; char c1[32], c2[32]; } LocList;
static const char *LOC_KEYS[] = { "Name", "Elevation", "Roads", "Rating" };

static int locations_view(void *c, int page) {
    LocList *x = (LocList *)c;
    int from, to, i, pages = page_rows(nL, 18, page, &from, &to);
    char st[256];
    printf("  Sorted " BOLD "%d" RST " places by " BOLD "%s" RST " with " CYN BOLD "%s Sort" RST
           GRY "  ·  %s comparisons · %s moves" RST "\n", nL, LOC_KEYS[x->key], SORT_OPTS[x->alg], x->c1, x->c2);
    box_top("Locations");
    box_line(GRY "%3s  %-" NW "s %7s %6s  %-10s %9s" RST, "ID", "Name", "Elev", "Roads", "Rating", "Visit");
    for (i = from; i < to; i++) {
        int s = x->idx[i];
        char v[16];
        stars(L[s].rating, st);
        if (L[s].visit) snprintf(v, sizeof v, "%d min", L[s].visit); else strcpy(v, "—");
        box_line(GRY "%3d" RST "  %-" NW "s %5d m %6d  %s %*s%s", s, L[s].name, L[s].elev, degree(s),
                 L[s].rating ? st : GRY "—         " RST, 9 - vis_len(v), "", v);
    }
    box_bottom();
    return pages;
}
static void view_locations(void) {
    static const View V[] = { {"List", locations_view} };
    static LocList x;
    CmpFn fns[] = { cmp_loc_name, cmp_loc_elev, cmp_loc_deg, cmp_loc_rating };
    int i;
    screen(CR_MANAGER " › All Locations");
    if ((x.key = choose_inline("Sort by", LOC_KEYS, 4, 0)) < 0) return;
    if ((x.alg = choose_inline("Using  ", SORT_OPTS, 5, 3)) < 0) return;
    for (i = 0; i < nL; i++) x.idx[i] = i;
    sort_idx(x.idx, nL, fns[x.key], x.alg);
    fmt_num(g_comparisons, x.c1); fmt_num(g_moves, x.c2);
    show_views(CR_MANAGER " › All Locations", V, 1, &x, NULL);
}

static int roads_view(void *c, int page) {
    RoadList *x = (RoadList *)c;
    int from, to, i, pages = page_rows(x->n, 16, page, &from, &to);
    char c1[32];
    fmt_num(g_comparisons, c1);
    printf("  " BOLD "%d" RST " roads sorted by " BOLD "%s" RST " with " CYN BOLD "Quick Sort" RST GRY "  ·  %s comparisons" RST "\n",
           nR, METRIC_NAME[g_sort_metric], c1);
    box_top("Roads");
    box_line(GRY "%3s  %-" NW "s   %-" NW "s %6s %5s %5s  %s" RST, "#", "From", "To", "km", "min*", "Tk", "Status");
    for (i = from; i < to; i++) {
        Road *r = &R[x->idx[i]];
        box_line(GRY "%3d" RST "  %-" NW "." NW "s " GRY "⇄" RST " %-" NW "." NW "s %6.1f %s%5d" RST " %5d  %s",
                 i + 1, L[r->u].name, L[r->v].name, r->km, TRAFFIC_COL[r->traffic], road_time(x->idx[i]), r->fare,
                 r->blocked ? RED "CLOSED" RST : r->traffic ? TRAFFIC_NAME[r->traffic] : GRN "open" RST);
    }
    box_bottom();
    printf("  " GRY "* minutes in today's traffic (normal time × 1.5 slow, × 2 heavy, × 3 jam)" RST "\n");
    return pages;
}
static void view_roads(void) {
    static const View V[] = { {"List", roads_view} };
    static RoadList x;
    int m, i;
    screen(CR_MANAGER " › All Roads");
    if ((m = choose_inline("Sort roads by", METRIC_OPTS, 3, 0)) < 0) return;
    for (i = 0; i < nR; i++) x.idx[i] = i;
    x.n = nR;
    g_sort_metric = m;
    sort_idx(x.idx, nR, cmp_road, S_QUICK);
    show_views(CR_MANAGER " › All Roads", V, 1, &x, NULL);
}

static void find_location_screen(void) {
    for (;;) {
        int id, v, rs[MAX_LOC], n = 0, i;
        char st[256];
        screen(CR_MANAGER " › Find a Location");
        intro("Binary + Linear Search + LCS", "Type: the list shows which search found each place.",
              "An exact name is found with binary search on the alphabetically sorted names (Merge Sort). "
              "Part of a name uses linear search. A typo is matched with LCS similarity. Turn on Trace Mode to see each step.");
        if ((id = pick_location("Search", -1)) < 0) return;
        printf("\n");
        box_top(L[id].name);
        box_line("ID " BOLD "%d" RST "   ·   elevation " BOLD "%d m" RST "   ·   " BOLD "%d" RST " road%s",
                 id, L[id].elev, degree(id), degree(id) == 1 ? "" : "s");
        if (L[id].rating) { stars(L[id].rating,
                st); box_line("Tourist spot %s  ·  suggested visit " BOLD "%d min" RST, st, L[id].visit); }
        box_sep();
        box_line(GRY "Roads from here, nearest first (Insertion Sort):" RST);
        for (v = 0; v < nL; v++) if (adj[id][v] >= 0) rs[n++] = adj[id][v];
        g_sort_metric = M_DIST;
        sort_idx(rs, n, cmp_road, S_INSERTION);
        for (i = 0; i < n; i++) {
            Road *r = &R[rs[i]];
            int o = r->u == id ? r->v : r->u;
            box_line("  → %-" NW "s %6.1f km %s%5d min" RST "   Tk %-5d %s%s" RST, L[o].name, r->km,
                    TRAFFIC_COL[r->traffic],
                     road_time(rs[i]), r->fare, r->blocked ? RED : TRAFFIC_COL[r->traffic],
                     r->blocked ? "CLOSED" : r->traffic ? TRAFFIC_NAME[r->traffic] : "");
        }
        if (!n) box_line(GRY "  (no roads yet)" RST);
        box_bottom();
        if (!again_or_back("Search again")) return;
    }
}

static void add_road(int a) {
    int b, r, mn, fare;
    double km;
    if (a < 0) {
        screen(CR_MANAGER " › Add / Update Road");
        if ((a = pick_location("Road from", -1)) < 0) return;
    }
    if ((b = pick_location("Road to", a)) < 0) return;
    r = adj[a][b];
    if (r >= 0) {
        char q[200];
        snprintf(q, sizeof q, "A road %s ⇄ %s already exists (%.1f km). Update it?", L[a].name, L[b].name, R[r].km);
        if (!ask_yesno(q, 0)) return;
    } else if (nR >= MAX_ROAD) { msg_err("The map already has the maximum of %d roads.", MAX_ROAD); return; }
    if (!ask_double("Distance in km", 0.1, 1000, r >= 0, r >= 0 ? R[r].km : 0, &km)) return;
    {
        int est_t = (int)(km * 3 + 0.5), est_f = (int)(km * 5 + 0.5);
        if (est_t < 1) est_t = 1;
        if (!ask_int("Travel time in minutes", 1, 1440, 1, r >= 0 ? R[r].min : est_t, &mn)) return;
        if (!ask_int("Fare in Tk", 0, 100000, 1, r >= 0 ? R[r].fare : est_f, &fare)) return;
    }
    if (r < 0) { r = nR++; R[r].u = a; R[r].v = b; R[r].blocked = 0; R[r].traffic = 0; }
    R[r].km = km; R[r].min = mn; R[r].fare = fare;
    rebuild_adj();
    g_dirty = 1;
    msg_ok("Saved road " BOLD "%s ⇄ %s" RST ": %.1f km, %d min, Tk %d", L[a].name, L[b].name, km, mn, fare);
}

/* the free spot farthest from every place (columns count half: cells are tall) */
static void suggest_spot(int *bx, int *by) {
    int best = -1, x, y, i;
    *bx = 2; *by = 2;
    for (y = 0; y < MAP_H; y++)
        for (x = 1; x < MAP_W - 12; x++) {
            int dmin = 1 << 30;
            for (i = 0; i < nL; i++) {
                int ddx = (x - L[i].x) / 2, ddy = y - L[i].y, d2 = ddx * ddx + ddy * ddy;
                if (d2 < dmin) dmin = d2;
            }
            if (dmin > best && spot_taken(x, y, -1) < 0) { best = dmin; *bx = x; *by = y; }
        }
}

static void add_location(void) {
    char name[64];
    int e, r, v = 0, id, bx, by, mx, my, who;
    screen(CR_MANAGER " › Add Location");
    if (nL >= MAX_LOC) { msg_err("The map already has the maximum of %d locations.",
            MAX_LOC); pause_key(NULL); return; }
    for (;;) {
        read_line("Name " GRY "(Enter = cancel)" RST ":", name, sizeof name);
        if (!name[0]) return;
        if (strlen(name) >= NAME_LEN) msg_err("Keep the name under %d characters.", NAME_LEN);
        else if (is_number(name)) msg_err("A name can't be only a number (numbers are IDs).");
        else if (strchr(name, '_')) msg_err("Please don't use '_' in names.");
        else if (find_exact(name, 0) >= 0) msg_err("\"%s\" already exists.", name);
        else break;
    }
    ask_int("Elevation in metres", -100, 9000, 1, 10, &e);
    ask_int("Tourist rating 0–10 " GRY "(0 = not a tourist spot)" RST, 0, 10, 1, 0, &r);
    if (r > 0) ask_int("Suggested visit time in minutes", 5, 600, 1, 60, &v);
    suggest_spot(&bx, &by);
    map_draw("Where is it on the map?  (column 0-71 → , row 0-18 ↓)", NULL);
    for (;;) {
        ask_int("Map column " GRY "(0 = far west, 71 = far east)" RST, 0, MAP_W - 1, 1, bx, &mx);
        ask_int("Map row    " GRY "(0 = far north, 18 = far south)" RST, 0, MAP_H - 1, 1, by, &my);
        if ((who = spot_taken(mx, my, -1)) < 0) break;
        msg_err("That spot is on or right next to %s. Try another one (suggested: %d, %d).", L[who].name, bx, by);
    }
    id = nL++;
    strcpy(L[id].name, name);
    L[id].elev = e; L[id].rating = r; L[id].visit = v; L[id].x = mx; L[id].y = my;
    rebuild_adj();
    g_dirty = 1;
    msg_ok("Added " BOLD "%s" RST " with ID %d.", name, id);
    while (ask_yesno("Connect it to another place with a road?", degree(id) == 0)) add_road(id);
    if (degree(id) == 0) msg_warn("%s has no roads yet, so no route can reach it.", name);
    pause_key(NULL);
}

static void remove_location(void) {
    int id, w = 0, i, d;
    char q[160];
    screen(CR_MANAGER " › Remove Location");
    if (nL <= 2) { msg_err("A map needs at least 2 locations."); pause_key(NULL); return; }
    if ((id = pick_location("Remove", -1)) < 0) return;
    d = degree(id);
    snprintf(q, sizeof q, "Remove " BOLD "%s" RST " and its %d road%s? This can't be undone.", L[id].name, d,
            d == 1 ? "" : "s");
    if (!ask_yesno(q, 0)) return;
    msg_ok("Removed %s.", L[id].name);
    for (i = 0; i < nR; i++)
        if (R[i].u != id && R[i].v != id) {
            Road x = R[i];
            if (x.u > id) x.u--;           /* IDs after the removed one shift down */
            if (x.v > id) x.v--;
            R[w++] = x;
        }
    nR = w;
    for (i = id; i < nL - 1; i++) L[i] = L[i + 1];
    nL--;
    rebuild_adj();
    forget_places();
    g_dirty = 1;
    if (id < nL) msg_info("Places after it moved up by one ID.");
    pause_key(NULL);
}

static void remove_road(void) {
    int a, b, r, i, parts;
    char q[160];
    screen(CR_MANAGER " › Remove Road");
    if ((a = pick_location("Road from", -1)) < 0) return;
    if ((b = pick_location("Road to", a)) < 0) return;
    r = adj[a][b];
    if (r < 0) { msg_err("There is no road between %s and %s.", L[a].name, L[b].name); pause_key(NULL); return; }
    snprintf(q, sizeof q, "Delete road " BOLD "%s ⇄ %s" RST " (%.1f km)?", L[a].name, L[b].name, R[r].km);
    if (!ask_yesno(q, 0)) return;
    for (i = r; i < nR - 1; i++) R[i] = R[i + 1];
    nR--;
    rebuild_adj();
    g_dirty = 1;
    msg_ok("Road deleted.");
    if ((parts = count_components(0)) > 1) msg_warn("The network is now split into %d regions.", parts);
    pause_key(NULL);
}

static void save_screen(void) {
    char path[128], prompt[256];
    screen(CR_MANAGER " › Save Map");
    snprintf(prompt, sizeof prompt, "Save as " GRY "[%s]" RST ":", g_map_path);
    read_line(prompt, path, sizeof path);
    if (!path[0]) strcpy(path, g_map_path);
    if (save_map(path)) {
        g_dirty = 0; g_on_disk = 1;
        snprintf(g_map_path, sizeof g_map_path, "%s", path);
        msg_ok("Saved %d locations and %d roads to " BOLD "%s" RST ".", nL, nR, path);
    }
    else msg_err("Could not write \"%s\".", path);
    pause_key(NULL);
}

static void load_screen(void) {
    char path[128], err[96], prompt[256];
    screen(CR_MANAGER " › Load Map");
    if (g_dirty && !ask_yesno("You have unsaved changes. Discard them?", 0)) return;
    snprintf(prompt, sizeof prompt, "Load from " GRY "[%s]" RST ":", g_map_path);
    read_line(prompt, path, sizeof path);
    if (!path[0]) strcpy(path, g_map_path);
    if (load_map(path, err)) {
        msg_ok("Loaded " BOLD "%s" RST ": %d locations, %d roads.", g_map_name, nL, nR);
        if (g_dirty) msg_warn("Some places shared a map spot and were moved apart. Save to keep the fix.");
    }
    else msg_err("Could not load \"%s\": %s. Your current map is unchanged.", path, err);
    pause_key(NULL);
}

static void feat_map_manager(void) {
    static const MenuItem MAP_MENU[] = {
        {0, "VIEW & SEARCH", 0, 0},
        {'1', "All Locations", "your choice of 5 sorts", "List places sorted by name, elevation, roads or rating, with any sort."},
        {'2', "All Roads", "Quick Sort", "List roads sorted by distance, time or fare, with their status."},
        {'3', "Find a Location", "Binary + Linear Search", "Find a place by exact name, part of a name, or even with a typo."},
        {0, "EDIT", 0, 0},
        {'4', "Add Location", "", "Add a new place with its elevation, tourist rating and map position."},
        {'5', "Add / Update Road", "", "Connect two places, or change a road's distance, time and fare."},
        {'6', "Remove Location", "", "Delete a place and every road connected to it."},
        {'7', "Remove Road", "", "Delete the road between two places."},
        {0, "FILE", 0, 0},
        {'s', "Save Map", "", "Save the current map to a text file."},
        {'l', "Load Map", "", "Load a map from a text file."},
        {'r', "Reset to Demo Map", "", "Replace the current map with the built-in Dhaka demo map."},
    };
    int sel = 1;
    for (;;) {
        int i = run_menu(CR_MANAGER, "Map Manager", MAP_MENU, COUNT(MAP_MENU), &sel);
        if (i < 0) return;
        switch (MAP_MENU[i].key) {
            case '1': view_locations(); break;
            case '2': view_roads(); break;
            case '3': find_location_screen(); break;
            case '4': add_location(); break;
            case '5': add_road(-1); pause_key(NULL); break;
            case '6': remove_location(); break;
            case '7': remove_road(); break;
            case 's': save_screen(); break;
            case 'l': load_screen(); break;
            case 'r':
                screen(CR_MANAGER " › Reset");
                if (ask_yesno("Replace the current map with the demo map?", 0)) {
                    load_demo(); g_dirty = 1; msg_ok("Demo map restored. Save it to keep it as your default.");
                    pause_key(NULL);
                }
                break;
        }
    }
}

/* ============================================================================
 * 25. SORTING BENCHMARK
 * ==========================================================================*/
static int *g_bench;                           /* data being sorted          */
static int cmp_bench(int a, int b) { return g_bench[a] < g_bench[b] ? -1 : g_bench[a] > g_bench[b]; }

static void feat_benchmark(void) {
    static const char *pat[] = { "Random", "Sorted", "Reversed", "Nearly sorted" };
    for (;;) {
        int n, p, a, i, *idx, fastest = 0, slowest = 0, okall = 1;
        double ms[S_COUNT];
        unsigned long long cmp[S_COUNT], mv[S_COUNT], maxc = 1;
        char title[96], c1[32], c2[32], br[512];
        screen(CR_BENCH);
        intro("Bubble · Selection · Insertion · Merge · Quick", "All five sorts race on the same data.",
              "Comparisons and moves are counted inside each algorithm, and time is measured with a "
              "high-resolution clock. Watch O(n²) fall behind O(n log n) as n grows.");
        if (!ask_int("Number of items", 10, 20000, 1, 3000, &n)) return;
        if ((p = choose_inline("Data pattern", pat, 4, 0)) < 0) return;
        g_bench = (int *)malloc(sizeof(int) * n);
        idx = (int *)malloc(sizeof(int) * n);
        if (!g_bench || !idx) { free(g_bench); free(idx); msg_err("Out of memory."); pause_key(NULL); return; }
        for (i = 0; i < n; i++) {
            if (p == 0) g_bench[i] = ((rand() << 15) ^ rand()) % 1000000;
            else if (p == 2) g_bench[i] = (n - i) * 3;
            else g_bench[i] = i * 3;
        }
        if (p == 3) for (i = 0; i < n / 20 + 1; i++) { int x = rand() % n, y = rand() % n, t = g_bench[x]; g_bench[x] = g_bench[y]; g_bench[y] = t; }
        printf("\n");
        for (a = 0; a < S_COUNT; a++) {
            double t0;
            printf("\r" EOL "  " YEL "»" RST " Running %s Sort on %d items…", SORT_OPTS[a], n);
            fflush(stdout);
            for (i = 0; i < n; i++) idx[i] = i;
            t0 = now_ms();
            sort_idx(idx, n, cmp_bench, a);
            ms[a] = now_ms() - t0;
            cmp[a] = g_comparisons; mv[a] = g_moves;
            for (i = 1; i < n; i++) if (g_bench[idx[i - 1]] > g_bench[idx[i]]) { okall = 0; break; }
            if (cmp[a] > maxc) maxc = cmp[a];
            if (ms[a] < ms[fastest]) fastest = a;
            if (ms[a] > ms[slowest]) slowest = a;
        }
        screen(CR_BENCH);
        snprintf(title, sizeof title, "%d items · %s data", n, pat[p]);
        box_top(title);
        box_line(GRY "%-10s %-11s %13s %12s %10s  %s" RST, "Algorithm", "Complexity", "Comparisons", "Moves", "Time",
                "comparisons");
        for (a = 0; a < S_COUNT; a++) {
            const char *col = a == fastest ? GRN : a == slowest ? RED : CYN;
            fmt_num(cmp[a], c1); fmt_num(mv[a], c2);
            bar(br, (double)cmp[a] / maxc, 12, col);
            box_line("%s%-10s" RST " " GRY "%s%*s" RST " %13s %12s %7.2f ms  %s", a == fastest ? GRN BOLD : "",
                     SORT_OPTS[a], SORT_BIGO[a], 11 - vis_len(SORT_BIGO[a]), "", c1, c2, ms[a], br);
        }
        box_sep();
        box_line(GRN "★ " RST "Fastest: " BOLD "%s Sort" RST " (%.2f ms)   " RED "■ " RST "Slowest: " BOLD "%s Sort" RST " (%.2f ms)",
                 SORT_OPTS[fastest], ms[fastest], SORT_OPTS[slowest], ms[slowest]);
        if (cmp[S_BUBBLE] > 0) {
            unsigned long long nl = cmp[S_MERGE] < cmp[S_QUICK] ? cmp[S_MERGE] : cmp[S_QUICK];
            if (nl < cmp[S_BUBBLE])
                box_line(CYN "» " RST "The O(n log n) sorts needed " BOLD "%.1f%%" RST " fewer comparisons than Bubble Sort.",
                         100.0 * (1.0 - (double)nl / cmp[S_BUBBLE]));
            else
                box_line(CYN "» " RST "On already sorted data, Bubble Sort stops after one pass: just O(n)!");
        }
        box_line(okall ? GRN "✔ " RST "All five results were verified to be correctly sorted."
                       : RED "✖ A result was not sorted correctly!" RST);
        box_bottom();
        free(g_bench); free(idx);
        g_bench = NULL;
        if (!again_or_back("Run again")) return;
    }
}

/* ============================================================================
 * 26. HELP, SPLASH, MAIN MENU
 * ==========================================================================*/
/* prints a coloured line centred in the screen width (measured, not guessed) */
static void center_line(const char *s) {
    int pad = (BOX_W - vis_len(s)) / 2;
    printf("%*s%s" RST EOL "\n", pad > 0 ? pad : 0, "", s);
}

static void print_logo(void) {
    center_line(CYN BOLD "╦═╗╔═╗╦ ╦╔╦╗╔═╗  ╔═╗╦  ╔═╗╔╗╔╔╗╔╔═╗╦═╗");
    center_line(LOGO2 BOLD "╠╦╝║ ║║ ║ ║ ║╣   ╠═╝║  ╠═╣║║║║║║║╣ ╠╦╝");
    center_line(TTL BOLD "╩╚═╚═╝╚═╝ ╩ ╚═╝  ╩  ╩═╝╩ ╩╝╚╝╝╚╝╚═╝╩╚═");
}

static int help_controls(void *c, int page) {
    (void)c; (void)page;
    print_logo();
    printf("\n");
    box_top("Controls");
    box_line(KEYBG " ↑ ↓ " RST " move     " KEYBG " Enter " RST " select     " KEYBG " Esc " RST " back     " KEYBG " ← → " RST " options / views");
    box_line(KEYBG " 0–9 · letters " RST " jump straight to a menu item");
    box_line("Pick a place by typing its " BOLD "name" RST ", " BOLD "part" RST " of it, its " BOLD "ID" RST ", or even with a " BOLD "typo" RST ".");
    box_line("The list follows as you type; " KEYBG " ↑ ↓ " RST " choose, " KEYBG " Enter " RST " confirms, " KEYBG " Esc " RST " cancels.");
    box_line("Result screens have views: " KEYBG " ← → " RST " switches between " BOLD "Map" RST " and the tables.");
    box_line("Turn on " YEL BOLD "Trace Mode" RST " (T) to watch every algorithm work step by step.");
    box_bottom();
    box_top("Map file");
    box_line("Maps are plain text. Save once from Map Manager to see the format.");
    box_line("On start the app loads " BOLD DEFAULT_MAP RST " if it exists, otherwise the demo map.");
    box_bottom();
    return 1;
}
static int help_algorithms(void *c, int page) {
    static const char *rows[][2] = {
        {"City Map", "Dijkstra on the character grid draws every road"},
        {"Shortest Route", "Dijkstra's algorithm (live traffic for Time)"},
        {"Fewest Stops", "Breadth-First Search (ties: shorter route)"},
        {"All Possible Routes", "DFS + backtracking (recursion), Merge Sort"},
        {"Connectivity Check", "Depth-First Search (recursion)"},
        {"Traffic & Closures", "Graph update: edge weights × 1.5 / 2 / 3"},
        {"Minimum Road Network", "Kruskal (Merge Sort + Union-Find), Prim"},
        {"Errand Planner", "Topological Sort (Kahn/BFS and DFS), DFS cycle"},
        {"Budget Tour Planner", "0/1 Knapsack DP, Fractional Knapsack (Quick Sort)"},
        {"Fare & Payment", "Coin Change DP, 0/1 Knapsack (subset sum)"},
        {"Route Analysis", "LCS, LIS, LDS, LNDS, LNIS"},
        {"Place picker", "Binary Search, Linear Search, LCS similarity"},
        {"Map Manager", "all 5 sorts, Insertion Sort for nearest roads"},
        {"Sorting Benchmark", "Bubble, Selection, Insertion, Merge, Quick"},
    };
    int i;
    (void)c; (void)page;
    box_top("Feature → Algorithm");
    for (i = 0; i < COUNT(rows); i++) box_line(CYN "%-22s" RST " %s", rows[i][0], rows[i][1]);
    box_bottom();
    return 1;
}
static void feat_help(void) {
    static const View V[] = { {"Controls", help_controls}, {"Algorithms", help_algorithms} };
    show_views(CR_HELP, V, 2, NULL, NULL);
}

static char g_trace_label[32] = "Trace Mode: OFF";
static MenuItem MAIN_MENU[] = {
    {0, "CITY MAP & ROUTES", 0, 0},
    {'0', "City Map & Traffic", "Live traffic", "The whole city with live traffic: set jams, rush hour, close roads."},
    {'1', "Shortest Route", "Dijkstra", "Best route by distance, fare or live-traffic time, shown on the map."},
    {'2', "Fewest Stops", "BFS", "The route that uses the fewest roads, explored level by level."},
    {'3', "All Possible Routes", "DFS + Backtracking", "Every route between two places, ranked by distance, time or fare."},
    {0, "ROAD NETWORK", 0, 0},
    {'4', "Connectivity Check", "DFS", "Which regions are connected, and can one place reach another?"},
    {'5', "Minimum Road Network", "Prim + Kruskal", "Cheapest set of roads that still connects every place (spanning tree)."},
    {0, "TRIP PLANNING", 0, 0},
    {'6', "Errand Planner", "Topological Sort", "Order errands with rules like \"bank before market\", then route them."},
    {'7', "Budget Tour Planner", "0/1 + Fractional Knapsack", "Pick the best tourist spots that fit your time budget."},
    {'8', "Fare & Payment", "Coin Change DP", "Fewest notes for a fare, and which notes from your wallet to hand over."},
    {'9', "Route Analysis", "LCS · LIS · LDS", "Compare two routes and study the elevation profile of a trip."},
    {0, "TOOLS", 0, 0},
    {'m', "Map Manager", "Search + Sort", "View, search, add, remove, save and load locations and roads."},
    {'b', "Sorting Benchmark", "5 sorting algorithms", "Race all five sorting algorithms against each other on the same data."},
    {'t', g_trace_label, "step-by-step", "Show each algorithm's steps as it runs. Great for presentations."},
    {'h', "Help & About", "", "Controls, the feature-to-algorithm table, and the map file."},
    {'q', "Quit", "", "Exit Route Planner."},
};

/* ---- landing page: minimal, framed, centred in the terminal --------------
 *  Only the essentials: logo, one line about the loaded map, three actions.
 *  The menu keys (0-9, M, B) still work here as shortcuts.                 */

/* a border of the frame: ╭──╮ or ╰──╯ */
static void land_edge(const char *l, const char *r) {
    printf(BRD "%s", l);
    rep("─", BOX_W - 2);
    printf("%s" RST EOL "\n", r);
}
/* one row inside the frame (content up to CW visible characters) */
static void land_row(const char *s) {
    char buf[4096];
    int len;
    snprintf(buf, sizeof buf, "%s", s);
    if ((len = vis_len(buf)) > CW) { clip_vis(buf, CW); len = CW; }
    printf(BRD "│" RST " %s" RST, buf);
    rep(" ", CW - len);
    printf(" " BRD "│" RST EOL "\n");
}
static void land_center(const char *s) {
    char buf[4096];
    int pad = (CW - vis_len(s)) / 2;
    snprintf(buf, sizeof buf, "%*s%s", pad > 0 ? pad : 0, "", s);
    land_row(buf);
}

/* Start screen. Returns the key that left it: Enter starts, H = help,
 * Q / Esc = quit, and a menu key opens that feature straight away.     */
static int splash(const char *note) {
    int w, h, k, rows, small, top;
    char line[512], name[64], date[32], clk[16];
    time_t now = time(NULL);
    struct tm *tmv = localtime(&now);
    strftime(date, sizeof date, "%d-%m-%Y", tmv);
    strftime(clk, sizeof clk, "%H:%M", tmv);
    term_size(&w, &h);
    small = w < BOX_W + 2 || h < SCREEN_H;
    rows = 18 + (note && *note) + small;                  /* rows printed below */
    update_margin();                                      /* centre across ...  */
    top = h > rows ? (h - rows) / 2 : 0;                  /* ... and down       */

    printf(CLS HIDE_CUR);
    for (k = 0; k < top; k++) printf("\n");
    land_edge("╭", "╮");
    land_row("");
    land_row("");
    land_center(CYN BOLD "╦═╗╔═╗╦ ╦╔╦╗╔═╗  ╔═╗╦  ╔═╗╔╗╔╔╗╔╔═╗╦═╗");
    land_center(LOGO2 BOLD "╠╦╝║ ║║ ║ ║ ║╣   ╠═╝║  ╠═╣║║║║║║║╣ ╠╦╝");
    land_center(TTL BOLD "╩╚═╚═╝╚═╝ ╩ ╚═╝  ╩  ╩═╝╩ ╩╝╚╝╝╚╝╚═╝╩╚═");
    land_row("");
    land_center(GRY "Find routes  ·  Plan trips  ·  See the algorithms at work");
    land_row("");
    land_center(BRD "────────────");
    land_row("");
    trunc_vis(name, g_map_name, 24);
    snprintf(line, sizeof line, WHT "%s" RST GRY "   ·   %d places   ·   %d roads" RST, name, nL, nR);
    land_center(line);
    if (note && *note) { snprintf(line, sizeof line, YEL "▲ " RST "%s", note); land_center(line); }
    if (small) {
        snprintf(line, sizeof line, YEL "▲ " RST GRY "Best viewed at %d×%d or larger (now %d×%d)." RST, BOX_W + 2, SCREEN_H, w, h);
        land_center(line);
    }
    land_row("");
    land_row("");
    land_center(SELBG "  Enter  ▸  Start  " RST "       " KEYBG " H " RST GRY " Help" RST "       " KEYBG " Q " RST GRY " Quit" RST);
    land_row("");
    snprintf(line, sizeof line, " " GRY "%s%*s%s" RST, date, CW - 2 - vis_len(date) - vis_len(clk), "", clk);
    land_row(line);
    land_edge("╰", "╯");
    printf(EOS);
    for (;;) {
        k = wait_key();
        if (k == K_ENTER || k == ' ' || k == K_RIGHT) return K_ENTER;
        if (k == K_ESC) return 'q';
        if (k > 0 && k < 256) {
            int i;
            for (i = 0; i < COUNT(MAIN_MENU); i++)
                if (MAIN_MENU[i].key && tolower(k) == MAIN_MENU[i].key && tolower(k) != 't') return tolower(k);
        }
    }
}

static void goodbye(void) {
    printf(CLS "\n\n");
    print_logo();
    printf("\n");
    center_line("Thanks for using Route Planner. " GRN "Safe travels!");
    printf("\n");
    graceful_exit();
}

static void quit_flow(void) {
    printf("\n");
    if (g_dirty) {
        static const char *o[] = { "Save & quit", "Quit without saving", "Cancel" };
        char file[64];
        const char *base = g_map_path, *p;
        int c;
        for (p = g_map_path; *p; p++) if (*p == '/' || *p == '\\') base = p + 1;   /* file name only */
        trunc_vis(file, base, 24);
        msg_warn("You have unsaved changes. Saving writes them to %s.", file);
        c = choose_inline("Quit:", o, 3, 0);
        if (c == 0) {
            if (save_map(g_map_path)) msg_ok("Saved to %s.", g_map_path);
            else { msg_err("Could not save to %s.", g_map_path); pause_key(NULL); return; }
        } else if (c != 1) return;
    } else if (!ask_yesno("Quit Route Planner?", 1)) return;
    goodbye();
}

/* runs the feature behind a main-menu key */
static void run_action(int key) {
    switch (key) {
        case '0': feat_city_map(); break;
        case '1': feat_shortest(); break;
        case '2': feat_fewest(); break;
        case '3': feat_all_routes(); break;
        case '4': feat_connectivity(); break;
        case '5': feat_mst(); break;
        case '6': feat_errands(); break;
        case '7': feat_tour(); break;
        case '8': feat_fare(); break;
        case '9': feat_analysis(); break;
        case 'm': feat_map_manager(); break;
        case 'b': feat_benchmark(); break;
        case 't': g_trace = !g_trace; break;
        case 'h': feat_help(); break;
        case 'q': quit_flow(); break;
    }
}

int main(void) {
    int sel = 1;
    char note[160] = "";
    term_init();
    srand((unsigned)time(NULL));
    {
        FILE *f = fopen(DEFAULT_MAP, "r");
        if (f) {
            char err[96];
            fclose(f);
            if (!load_map(DEFAULT_MAP, err)) {
                load_demo();
                snprintf(note, sizeof note, "Could not read %s (%s). Using the demo map.", DEFAULT_MAP, err);
            }
        } else load_demo();
    }
    if (g_tty) {                                  /* start screen, then maybe a shortcut */
        int k = splash(note), i;
        for (i = 0; i < COUNT(MAIN_MENU); i++) if (MAIN_MENU[i].key == k) sel = i;
        if (k != K_ENTER) run_action(k);
    }
    for (;;) {
        int i;
        snprintf(g_trace_label, sizeof g_trace_label, "Trace Mode: %s", g_trace ? "ON" : "OFF");
        i = run_menu("Home", "Main Menu", MAIN_MENU, COUNT(MAIN_MENU), &sel);
        run_action(i < 0 ? 'q' : MAIN_MENU[i].key);
    }
    return 0;
}
