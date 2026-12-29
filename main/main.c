#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_mac.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

#include "esp_vfs_fat.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "driver/gpio.h"
#include "sdmmc_cmd.h"

#include "lcd1602_i2c.h"

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif

#define AP_SSID     "Ai"
#define AP_PASSWORD "12345678"
#define HTTP_PORT   80

#define MOUNT_POINT "/sdcard"

#define PIN_NUM_MISO 19
#define PIN_NUM_MOSI 23
#define PIN_NUM_CLK  18
#define PIN_NUM_CS   5

static const char *TAG = "AP_LCD";
static const char *TAG_SD = "SD_CARD";

static bool s_sd_mounted = false; /* смонтирована ли SD-карта */

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

/* ---------- URL decode ---------- */
static void url_decode(char *s)
{
    char *p = s;
    while (*p) {
        if (*p == '+') {
            *p = ' ';
        } else if (*p == '%' && p[1] && p[2]) {
            char hex[3] = { p[1], p[2], 0 };
            *p = (char)strtol(hex, NULL, 16);
            memmove(p + 1, p + 3, strlen(p + 3) + 1);
        }
        p++;
    }
}

/* ---------- Транслитерация UTF-8 -> ASCII ---------- */
static void transliterate_utf8_to_ascii(const char *src, char *dst, size_t dst_size)
{
    typedef struct {
        uint16_t codepoint;
        const char *ascii;
    } tr_t;

    static const tr_t table[] = {
        {0x0410, "A"}, {0x0411, "B"}, {0x0412, "V"}, {0x0413, "G"},
        {0x0414, "D"}, {0x0415, "E"}, {0x0401, "Yo"}, {0x0416, "Zh"},
        {0x0417, "Z"}, {0x0418, "I"}, {0x0419, "Y"}, {0x041A, "K"},
        {0x041B, "L"}, {0x041C, "M"}, {0x041D, "N"}, {0x041E, "O"},
        {0x041F, "P"}, {0x0420, "R"}, {0x0421, "S"}, {0x0422, "T"},
        {0x0423, "U"}, {0x0424, "F"}, {0x0425, "Kh"}, {0x0426, "Ts"},
        {0x0427, "Ch"}, {0x0428, "Sh"}, {0x0429, "Shch"}, {0x042A, ""},
        {0x042B, "Y"}, {0x042C, ""}, {0x042D, "E"}, {0x042E, "Yu"},
        {0x042F, "Ya"},
        {0x0430, "a"}, {0x0431, "b"}, {0x0432, "v"}, {0x0433, "g"},
        {0x0434, "d"}, {0x0435, "e"}, {0x0451, "yo"}, {0x0436, "zh"},
        {0x0437, "z"}, {0x0438, "i"}, {0x0439, "y"}, {0x043A, "k"},
        {0x043B, "l"}, {0x043C, "m"}, {0x043D, "n"}, {0x043E, "o"},
        {0x043F, "p"}, {0x0440, "r"}, {0x0441, "s"}, {0x0442, "t"},
        {0x0443, "u"}, {0x0444, "f"}, {0x0445, "kh"}, {0x0446, "ts"},
        {0x0447, "ch"}, {0x0448, "sh"}, {0x0449, "shch"}, {0x044A, ""},
        {0x044B, "y"}, {0x044C, ""}, {0x044D, "e"}, {0x044E, "yu"},
        {0x044F, "ya"},
    };

    size_t di = 0;
    const unsigned char *p = (const unsigned char *)src;

    while (*p && di + 1 < dst_size) {
        if (*p < 0x80) {
            dst[di++] = *p++;
        } else if ((*p == 0xD0 || *p == 0xD1) && p[1]) {
            uint16_t cp = ((uint16_t)(*p & 0x1F) << 6) | (p[1] & 0x3F);
            p += 2;

            const char *rep = "?";
            for (int i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
                if (table[i].codepoint == cp) {
                    rep = table[i].ascii;
                    break;
                }
            }
            for (const char *r = rep; *r && di + 1 < dst_size; r++) {
                dst[di++] = *r;
            }
        } else {
            p++;
            dst[di++] = '?';
        }
    }
    dst[di] = '\0';
}

/* ---------- SD карта: монтирование и просмотр ---------- */
static void list_dir(const char *path)
{
    DIR *dir = opendir(path);
    if (!dir) {
        ESP_LOGE(TAG_SD, "Failed to open directory: %s", path);
        return;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_type == DT_DIR) {
            ESP_LOGI(TAG_SD, "  [DIR]  %s/%s", path, entry->d_name);
        } else {
            ESP_LOGI(TAG_SD, "  [FILE] %s/%s", path, entry->d_name);
        }
    }
    closedir(dir);
}

static esp_err_t sd_card_mount(void)
{
    esp_err_t ret;
    sdmmc_card_t *card;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = true,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    ret = spi_bus_initialize(host.slot, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG_SD, "Failed to initialize SPI bus");
        return ret;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = PIN_NUM_CS;
    slot_config.host_id = host.slot;

    ret = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &card);
    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG_SD, "Failed to mount filesystem. Card may not be FAT32.");
        } else {
            ESP_LOGE(TAG_SD, "Failed to initialize card: %s", esp_err_to_name(ret));
        }
        spi_bus_free(host.slot);
        return ret;
    }

    sdmmc_card_print_info(stdout, card);
    ESP_LOGI(TAG_SD, "SD card mounted at %s", MOUNT_POINT);
    s_sd_mounted = true;
    return ESP_OK;
}

/* ---------- Заметки в ОЗУ ---------- */
#define NOTES_MAX      8
#define NOTE_NAME_MAX  40
#define NOTE_TEXT_MAX  96

typedef struct {
    char name[NOTE_NAME_MAX];
    char text[NOTE_TEXT_MAX];
} note_t;

/* Заметки хранятся во внутренней флеш-памяти (NVS), ключ "notes". */
#define NVS_NAMESPACE  "lcd_notes"
#define NVS_KEY_BOOT   "boot_idx"
#define NOTES_NVS_KEY  "notes"

static note_t s_notes[NOTES_MAX];
static int s_note_count = 0;
static int s_current_note = -1;   /* индекс заметки, показанной на LCD, или -1 */

static int note_add(const char *name, const char *text)
{
    if (s_note_count >= NOTES_MAX) return -1;

    note_t *n = &s_notes[s_note_count];
    strncpy(n->name, name, NOTE_NAME_MAX - 1);
    n->name[NOTE_NAME_MAX - 1] = '\0';
    strncpy(n->text, text, NOTE_TEXT_MAX - 1);
    n->text[NOTE_TEXT_MAX - 1] = '\0';

    return s_note_count++;
}

/* Удаляет заметку с индексом idx, сдвигая массив. Возвращает 0 при успехе. */
static int note_delete(int idx)
{
    if (idx < 0 || idx >= s_note_count) return -1;

    for (int i = idx; i < s_note_count - 1; i++) {
        s_notes[i] = s_notes[i + 1];
    }
    s_note_count--;

    if (s_current_note == idx) {
        s_current_note = -1;
    } else if (s_current_note > idx) {
        s_current_note--;
    }
    return 0;
}

/* Упаковывает заметки в буфер: [count][len имя][имя][len текст][текст]... */
static int notes_pack(uint8_t *buf, size_t buf_size)
{
    size_t o = 0;
    if (o + 1 > buf_size) return -1;
    buf[o++] = (uint8_t)s_note_count;

    for (int i = 0; i < s_note_count; i++) {
        uint8_t nl = (uint8_t)strlen(s_notes[i].name);
        uint8_t tl = (uint8_t)strlen(s_notes[i].text);

        if (o + 1 + nl + 1 + tl > buf_size) return -1;
        buf[o++] = nl;
        memcpy(buf + o, s_notes[i].name, nl); o += nl;
        buf[o++] = tl;
        memcpy(buf + o, s_notes[i].text, tl); o += tl;
    }
    return (int)o;
}

/* Сохраняет все заметки во внутреннюю флеш-память (NVS). */
static void notes_save(void)
{
    uint8_t buf[1 + NOTES_MAX * (2 + NOTE_NAME_MAX + NOTE_TEXT_MAX)];
    int len = notes_pack(buf, sizeof(buf));
    if (len < 0) {
        ESP_LOGE(TAG, "Failed to pack notes");
        return;
    }

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed on save");
        return;
    }
    esp_err_t err = nvs_set_blob(h, NOTES_NVS_KEY, buf, len);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Saved %d note(s) to NVS", s_note_count);
    } else {
        ESP_LOGE(TAG, "Failed to save notes to NVS: %s", esp_err_to_name(err));
    }
}

/* Загружает заметки из NVS. Возвращает true, если данные найдены. */
static bool notes_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }

    size_t len = 0;
    if (nvs_get_blob(h, NOTES_NVS_KEY, NULL, &len) != ESP_OK || len < 1) {
        nvs_close(h);
        return false;
    }

    uint8_t *buf = malloc(len);
    if (!buf) {
        nvs_close(h);
        return false;
    }
    if (nvs_get_blob(h, NOTES_NVS_KEY, buf, &len) != ESP_OK) {
        free(buf);
        nvs_close(h);
        return false;
    }
    nvs_close(h);

    size_t o = 0;
    uint8_t count = buf[o++];
    if (count > NOTES_MAX) count = NOTES_MAX;

    s_note_count = 0;
    for (int i = 0; i < count; i++) {
        char name[NOTE_NAME_MAX] = {0};
        char text[NOTE_TEXT_MAX] = {0};

        if (o + 1 > len) break;
        uint8_t nl = buf[o++];
        if (nl >= NOTE_NAME_MAX) nl = NOTE_NAME_MAX - 1;
        if (o + nl > len) break;
        memcpy(name, buf + o, nl); o += nl;

        if (o + 1 > len) break;
        uint8_t tl = buf[o++];
        if (tl >= NOTE_TEXT_MAX) tl = NOTE_TEXT_MAX - 1;
        if (o + tl > len) break;
        memcpy(text, buf + o, tl); o += tl;

        note_add(name, text);
    }
    free(buf);
    ESP_LOGI(TAG, "Loaded %d note(s) from NVS", s_note_count);
    return true;
}

/* Заполняет заметки: сначала пробуем прочитать из NVS, иначе — стартовые. */
static void notes_init(void)
{
    if (notes_load()) {
        return;   /* заметки уже есть во внутренней памяти */
    }

    static const char *defs[][2] = {
        { "Заметка 1", "Привет! Это первая заметка, она хранится в памяти." },
        { "Заметка 2", "Вторая заметка тоже живёт во внутренней памяти." },
        { "Заметка 3", "Третья заметка: ESP32 + LCD1602 + Wi-Fi." },
    };

    s_note_count = 0;
    for (int i = 0; i < sizeof(defs) / sizeof(defs[0]) && s_note_count < NOTES_MAX; i++) {
        note_add(defs[i][0], defs[i][1]);
    }
    notes_save();   /* сохраняем стартовые заметки во внутреннюю память */
}

/* Сбрасывает заметки к стандартным (3 стартовые) и сохраняет в NVS. */
static void notes_reset_default(void)
{
    static const char *defs[][2] = {
        { "Заметка 1", "Привет! Это первая заметка, она хранится в памяти." },
        { "Заметка 2", "Вторая заметка тоже живёт во внутренней памяти." },
        { "Заметка 3", "Третья заметка: ESP32 + LCD1602 + Wi-Fi." },
    };

    s_note_count = 0;
    for (int i = 0; i < sizeof(defs) / sizeof(defs[0]) && s_note_count < NOTES_MAX; i++) {
        note_add(defs[i][0], defs[i][1]);
    }
    s_current_note = -1;
    notes_save();
}

/* ---------- Кнопка BOOT (GPIO0): удержание ~1 c очищает заметки ---------- */
#define BOOT_GPIO      GPIO_NUM_0
#define BOOT_HOLD_MS   1000
#define BOOT_POLL_MS   50

static void show_note_on_lcd(const note_t *note);

static void boot_button_task(void *arg)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BOOT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,   /* кнопка замыкает на GND */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    int held = 0;
    while (1) {
        /* кнопка нажата = низкий уровень */
        if (gpio_get_level(BOOT_GPIO) == 0) {
            held += BOOT_POLL_MS;
            if (held >= BOOT_HOLD_MS) {
                ESP_LOGW(TAG, "BOOT held: resetting notes");
                notes_reset_default();

                lcd1602_clear();
                lcd1602_set_cursor(0, 0);
                lcd1602_print("Notes cleared");
                vTaskDelay(pdMS_TO_TICKS(1200));

                if (s_note_count > 0) {
                    show_note_on_lcd(&s_notes[0]);
                    s_current_note = 0;
                }
                held = 0;
                /* ждём отпускания кнопки, чтобы не сработало повторно */
                while (gpio_get_level(BOOT_GPIO) == 0) {
                    vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_MS));
                }
            }
        } else {
            held = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_MS));
    }
}

/* ---------- Счётчик запусков в NVS (кнопка EN перезагружает чип) ---------- */

/* Читает индекс, увеличивает его на 1 (по кругу) и сохраняет обратно.
 * Возвращает индекс заметки, которую нужно показать после этой загрузки. */
static int boot_cycle_next(int note_count)
{
    if (note_count <= 0) return -1;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed (%s), showing first note", esp_err_to_name(err));
        return 0;
    }

    int32_t idx = -1;
    if (nvs_get_i32(h, NVS_KEY_BOOT, &idx) != ESP_OK) {
        idx = -1;   /* ключа ещё нет — первый запуск */
    }

    idx = (idx + 1) % note_count;   /* 0 -> 1 -> ... -> note_count-1 -> 0 */
    nvs_set_i32(h, NVS_KEY_BOOT, idx);
    nvs_commit(h);
    nvs_close(h);

    ESP_LOGI(TAG, "Boot counter -> note #%ld", (long)idx + 1);
    return idx;
}

/* Показать первые 32 символа заметки: 16 в строке 1, 16 в строке 2. */
static void show_note_on_lcd(const note_t *note)
{
    const char *raw = note->text;

    /* убираем переводы строк, чтобы текст шёл непрерывно */
    char clean[NOTE_TEXT_MAX];
    size_t ci = 0;
    for (size_t i = 0; raw[i] && ci + 1 < sizeof(clean); i++) {
        char ch = raw[i];
        if (ch == '\r' || ch == '\n' || ch == '\t') {
            if (ci == 0 || clean[ci - 1] == ' ') continue;
            ch = ' ';
        }
        clean[ci++] = ch;
    }
    clean[ci] = '\0';

    char ascii[NOTE_TEXT_MAX];
    transliterate_utf8_to_ascii(clean, ascii, sizeof(ascii));

    lcd1602_clear();

    char line0[17] = {0};
    size_t n0 = MIN(strlen(ascii), 16);
    memcpy(line0, ascii, n0);
    lcd1602_set_cursor(0, 0);
    lcd1602_print(line0);

    if (strlen(ascii) > 16) {
        char line1[17] = {0};
        size_t n1 = MIN(strlen(ascii) - 16, 16);
        memcpy(line1, ascii + 16, n1);
        lcd1602_set_cursor(1, 0);
        lcd1602_print(line1);
    }

    ESP_LOGI(TAG, "Showing note: %s", note->name);
}

static int send_all(int sock, const char *data, int len)
{
    int sent = 0;
    while (sent < len) {
        int n = send(sock, data + sent, len - sent, 0);
        if (n <= 0) return -1;
        sent += n;
    }
    return sent;
}

/* Экранирует HTML-спецсимволы, чтобы имена/текст не ломали страницу. */
static void html_escape(const char *src, char *dst, size_t dst_size)
{
    size_t di = 0;
    for (const char *p = src; *p && di + 1 < dst_size; p++) {
        const char *rep = NULL;
        switch (*p) {
            case '&':  rep = "&amp;";  break;
            case '<':  rep = "&lt;";   break;
            case '>':  rep = "&gt;";   break;
            case '"':  rep = "&quot;"; break;
            case '\'': rep = "&#39;";  break;
            default:   break;
        }
        if (rep) {
            for (const char *r = rep; *r && di + 1 < dst_size; r++) dst[di++] = *r;
        } else {
            dst[di++] = *p;
        }
    }
    dst[di] = '\0';
}

/* Отдаёт HTML-страницу со списком заметок из ОЗУ. */
static void send_notes_page(int sock)
{
    const char *hdr =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/html; charset=utf-8\r\n"
        "Connection: close\r\n\r\n";
    send_all(sock, hdr, strlen(hdr));

    const char *head =
        "<!DOCTYPE html><html lang=\"ru\"><head><meta charset=\"UTF-8\">"
        "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
        "<title>Заметки на LCD</title><style>"
        "body{font-family:'Segoe UI',sans-serif;background:linear-gradient(135deg,#1a1a2e,#16213e,#0f3460);"
        "color:#fff;margin:0;padding:30px;min-height:100vh;}"
        "h1{text-shadow:0 0 10px rgba(0,255,255,.8);}"
        "ul{list-style:none;padding:0;max-width:600px;}"
        "li{margin:8px 0;display:flex;align-items:stretch;gap:8px;}"
        "a{flex:1;display:block;padding:14px 18px;background:rgba(255,255,255,.08);border-radius:8px;"
        "color:#00ffff;text-decoration:none;font-size:1.2rem;transition:background .2s;}"
        "a:hover{background:rgba(0,255,255,.2);}"
        "a.active{background:rgba(0,255,255,.35);box-shadow:0 0 12px rgba(0,255,255,.6);}"
        ".preview{display:block;color:#9fb3c8;font-size:.85rem;margin-top:4px;}"
        "a.del{flex:0 0 auto;display:flex;align-items:center;padding:0 16px;background:rgba(255,60,60,.25);"
        "color:#ff8080;font-size:1.4rem;font-weight:700;}"
        "a.del:hover{background:rgba(255,60,60,.5);color:#fff;}"
        ".empty{color:#aaa;}"
        "form{max-width:600px;margin-top:24px;display:flex;flex-direction:column;gap:10px;}"
        "input,textarea{padding:12px;border:none;border-radius:8px;font-size:1.1rem;font-family:inherit;}"
        "button{padding:12px;border:none;border-radius:8px;background:#00ffff;color:#1a1a2e;"
        "font-weight:700;font-size:1.1rem;cursor:pointer;}"
        "button:hover{background:#00cccc;}"
        "</style></head><body><h1>Заметки (ОЗУ)</h1><ul>";
    send_all(sock, head, strlen(head));

    if (s_note_count == 0) {
        const char *empty = "<li class=\"empty\">Пока нет заметок.</li>";
        send_all(sock, empty, strlen(empty));
    } else {
        for (int i = 0; i < s_note_count; i++) {
            char esc_name[NOTE_NAME_MAX * 6];
            char esc_text[NOTE_TEXT_MAX * 6];
            html_escape(s_notes[i].name, esc_name, sizeof(esc_name));
            html_escape(s_notes[i].text, esc_text, sizeof(esc_text));

            /* Отправляем по частям, чтобы не держать большой буфер на стеке. */
            char open[512];
            snprintf(open, sizeof(open),
                     "<li><a href=\"/note?id=%d\" class=\"%s\">%s"
                     "<span class=\"preview\">",
                     i, (i == s_current_note) ? "active" : "", esc_name);
            send_all(sock, open, strlen(open));
            send_all(sock, esc_text, strlen(esc_text));

            char close_tag[160];
            snprintf(close_tag, sizeof(close_tag),
                     "</span></a>"
                     "<a class=\"del\" href=\"/delete?id=%d\" title=\"Удалить\">&#215;</a></li>",
                     i);
            send_all(sock, close_tag, strlen(close_tag));
        }
    }

    const char *form =
        "</ul>"
        "<form method=\"GET\" action=\"/add\" accept-charset=\"UTF-8\">"
        "<input type=\"text\" name=\"name\" maxlength=\"39\" placeholder=\"Название заметки\" required>"
        "<textarea name=\"text\" maxlength=\"95\" rows=\"3\" placeholder=\"Текст заметки...\" required></textarea>"
        "<button type=\"submit\">Добавить заметку</button>"
        "</form>"
        "</body></html>";
    send_all(sock, form, strlen(form));
}

/* Извлекает значение параметра key из query-строки uri (после '?'). */
static int query_get(const char *uri, const char *key, char *out, size_t out_size)
{
    const char *q = strchr(uri, '?');
    if (!q) return -1;
    q++;

    size_t klen = strlen(key);
    while (*q) {
        const char *amp = strchr(q, '&');
        size_t seg_len = amp ? (size_t)(amp - q) : strlen(q);

        if (seg_len > klen && strncmp(q, key, klen) == 0 && q[klen] == '=') {
            const char *val = q + klen + 1;
            size_t vlen = seg_len - klen - 1;
            if (vlen >= out_size) vlen = out_size - 1;
            memcpy(out, val, vlen);
            out[vlen] = '\0';
            url_decode(out);
            return 0;
        }
        if (!amp) break;
        q = amp + 1;
    }
    return -1;
}

/* ---------- HTTP обработка ---------- */
static void handle_client(int sock)
{
    char buf[2048];
    int len = recv(sock, buf, sizeof(buf) - 1, 0);
    if (len <= 0) {
        close(sock);
        return;
    }
    buf[len] = '\0';

    char *line_end = strstr(buf, "\r\n");
    if (line_end) *line_end = '\0';

    char method[8] = {0}, uri[512] = {0};
    sscanf(buf, "%7s %511s", method, uri);

    if (strncmp(uri, "/notes", 6) == 0) {
        send_notes_page(sock);
    } else if (strncmp(uri, "/note", 5) == 0) {
        char idbuf[8] = {0};
        if (query_get(uri, "id", idbuf, sizeof(idbuf)) == 0) {
            int idx = atoi(idbuf);
            if (idx >= 0 && idx < s_note_count) {
                show_note_on_lcd(&s_notes[idx]);
                s_current_note = idx;
            }
        }

        const char *resp =
            "HTTP/1.1 303 See Other\r\n"
            "Location: /notes\r\n"
            "Connection: close\r\n\r\n";
        send_all(sock, resp, strlen(resp));
    } else if (strncmp(uri, "/delete", 7) == 0) {
        char idbuf[8] = {0};
        if (query_get(uri, "id", idbuf, sizeof(idbuf)) == 0) {
            note_delete(atoi(idbuf));
            notes_save();
        }

        const char *resp =
            "HTTP/1.1 303 See Other\r\n"
            "Location: /notes\r\n"
            "Connection: close\r\n\r\n";
        send_all(sock, resp, strlen(resp));
    } else if (strncmp(uri, "/add", 4) == 0) {
        char name[NOTE_NAME_MAX] = {0};
        char text[NOTE_TEXT_MAX] = {0};
        query_get(uri, "name", name, sizeof(name));
        query_get(uri, "text", text, sizeof(text));

        if (name[0] && text[0]) {
            note_add(name, text);
            notes_save();
        }

        const char *resp =
            "HTTP/1.1 303 See Other\r\n"
            "Location: /notes\r\n"
            "Connection: close\r\n\r\n";
        send_all(sock, resp, strlen(resp));
    } else if (strncmp(uri, "/?t=", 4) == 0) {
        char *text = uri + 4;
        url_decode(text);

        char ascii_text[128];
        transliterate_utf8_to_ascii(text, ascii_text, sizeof(ascii_text));

        if (strlen(ascii_text) > 32) ascii_text[32] = '\0';

        lcd1602_clear();
        lcd1602_set_cursor(0, 0);
        char line0[17] = {0};
        strncpy(line0, ascii_text, 16);
        lcd1602_print(line0);

        if (strlen(ascii_text) > 16) {
            lcd1602_set_cursor(1, 0);
            lcd1602_print(ascii_text + 16);
        }

        const char *resp =
            "HTTP/1.1 303 See Other\r\n"
            "Location: /notes\r\n"
            "Connection: close\r\n\r\n"
            "<html><body><h2>OK</h2><a href='/notes'>Назад</a></body></html>";
        send_all(sock, resp, strlen(resp));
    } else {
        const char *resp =
            "HTTP/1.1 303 See Other\r\n"
            "Location: /notes\r\n"
            "Connection: close\r\n\r\n";
        send_all(sock, resp, strlen(resp));
    }

    close(sock);
}

static void http_server_task(void *arg)
{
    int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (listen_sock < 0) {
        ESP_LOGE(TAG, "Unable to create socket");
        vTaskDelete(NULL);
        return;
    }

    int yes = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(HTTP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };

    if (bind(listen_sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        ESP_LOGE(TAG, "Socket unable to bind");
        close(listen_sock);
        vTaskDelete(NULL);
        return;
    }

    if (listen(listen_sock, 4) != 0) {
        ESP_LOGE(TAG, "Error occurred during listen");
        close(listen_sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "TCP HTTP server listening on port %d", HTTP_PORT);

    while (1) {
        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);
        int client = accept(listen_sock, (struct sockaddr *)&client_addr, &addr_len);
        if (client < 0) continue;
        handle_client(client);
    }
}

/* ---------- Wi-Fi ---------- */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "Station connected, MAC: " MACSTR, MAC2STR(event->mac));
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "Station disconnected, MAC: " MACSTR, MAC2STR(event->mac));
    }
}

static void wifi_init_softap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = AP_SSID,
            .ssid_len = strlen(AP_SSID),
            .channel = 1,
            .password = AP_PASSWORD,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .required = false },
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "SoftAP started. Open http://192.168.4.1/");
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(lcd1602_init());
    lcd1602_clear();
    lcd1602_set_cursor(0, 0);
    lcd1602_print("Ready...");

    /* Проверяем/монтируем файловую систему SD-карты
     * (если она не FAT32 — esp_vfs_fat_sdspi_mount отформатирует её).
     * Заметки хранятся во внутренней памяти (NVS), а не на карте. */
    if (sd_card_mount() == ESP_OK) {
        ESP_LOGI(TAG_SD, "Listing %s:", MOUNT_POINT);
        list_dir(MOUNT_POINT);
    }

    notes_init();

    /* Кнопка EN перезагружает чип — на каждом запуске показываем следующую
     * заметку по кругу (1 -> 2 -> 3 -> 1 ...). */
    int boot_idx = boot_cycle_next(s_note_count);
    if (boot_idx >= 0) {
        show_note_on_lcd(&s_notes[boot_idx]);
        s_current_note = boot_idx;
    }

    wifi_init_softap();

    xTaskCreate(http_server_task, "http_server", 8192, NULL, 5, NULL);
    xTaskCreate(boot_button_task, "boot_button", 3072, NULL, 4, NULL);
}