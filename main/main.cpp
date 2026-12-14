#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <string>
#include <sys/stat.h>
#include <vector>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "lvgl.h"

#include "apt_splash.hpp"
#include "emu_hal.hpp"

// Incluir smsplus.h por ultimo (define macros bitmap/cart/input/option)
extern "C" {
#include "smsplus.h"
}

namespace {

constexpr const char *kTag       = "AptSMS";
constexpr const char *kRomDirSms = "/sdcard/roms/sms";
constexpr const char *kRomDirGg  = "/sdcard/roms/gg";
constexpr const char *kRomDirSg  = "/sdcard/roms/sg";
constexpr const char *kSaveDir   = "/sdcard/saves/sms";

constexpr uint32_t kAudioRate     = 32000;
constexpr size_t   kAudioBufBytes = 16384;

// Buffers DMA compartilhados: suportam 1,25x (320x20) e 2x (320x16)
constexpr int kDstW      = 320;
constexpr int kMaxSliceH = 20;
constexpr int kVideoX    = 44; // Centralizado em 410 px (par)

enum class RomKind : uint8_t { SMS, GG, SG };

struct RomEntry {
    RomKind     kind;
    std::string filename;
    std::string display_name;
    std::string full_path;
};

// Video e paleta em SRAM interna
DRAM_ATTR uint16_t s_pal_be[256] = {};
uint8_t           *s_sms_vidbuf  = nullptr;
uint16_t          *s_dma_buf[2]  = {nullptr, nullptr};
int                s_dma_idx     = 0;

// Geometria ativa da sessao atual (todas coordenadas pares)
int  s_vid_y      = 64;
int  s_vid_h      = 240;
bool s_is_gg_mode = false;

// Estado do emulador
std::vector<RomEntry> s_roms;
std::string           s_cur_rom_base;
int                   s_volume_pct   = 75;
int                   s_tms_pal      = 0;
bool                  s_emu_loaded   = false;

std::atomic<bool>     s_running{false};
std::atomic<bool>     s_paused{false};
std::atomic<bool>     s_exit_game{false};
std::atomic<bool>     s_exit_factory{false};
std::atomic<bool>     s_menu_req{false};
std::atomic<int>      s_launch_idx{-1};
std::atomic<uint8_t>  s_pad_mask{0};
std::atomic<uint8_t>  s_sys_mask{0};

TaskHandle_t          s_emu_task     = nullptr;
TaskHandle_t          s_audio_task   = nullptr;
TaskHandle_t          s_input_task   = nullptr;
StreamBufferHandle_t  s_audio_sb     = nullptr;

// Objetos LVGL
lv_obj_t *s_scr_menu   = nullptr;
lv_obj_t *s_scr_play   = nullptr;
lv_obj_t *s_pause_ov   = nullptr;
lv_obj_t *s_lbl_vol    = nullptr;
lv_obj_t *s_lbl_pal    = nullptr;
lv_obj_t *s_lbl_status = nullptr;

// ============================================================
// UTILITARIOS DE ARQUIVOS E SAVES
// ============================================================
void ensure_dir(const char *path)
{
    struct stat st = {};
    if (stat(path, &st) != 0) mkdir(path, 0777);
}

bool classify_rom_ext(const std::string &name, RomKind &out_kind)
{
    size_t dot = name.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string ext = name.substr(dot);
    for (char &c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (ext == ".sms") { out_kind = RomKind::SMS; return true; }
    if (ext == ".gg")  { out_kind = RomKind::GG;  return true; }
    if (ext == ".sg")  { out_kind = RomKind::SG;  return true; }
    return false;
}

const char *kind_tag(RomKind k)
{
    switch (k) {
        case RomKind::GG: return "[GG] ";
        case RomKind::SG: return "[SG] ";
        default:          return "[SMS] ";
    }
}

std::string strip_ext(const std::string &name)
{
    size_t pos = name.find_last_of('.');
    return (pos == std::string::npos) ? name : name.substr(0, pos);
}

std::string make_save_path(const char *ext)
{
    return std::string(kSaveDir) + "/" + s_cur_rom_base + ext;
}

void scan_dir_roms(const char *dir_path)
{
    DIR *dir = opendir(dir_path);
    if (!dir) return;

    struct dirent *ent = nullptr;
    while ((ent = readdir(dir)) != nullptr) {
        if (ent->d_name[0] == '.') continue;
        std::string fname = ent->d_name;
        RomKind k = RomKind::SMS;
        if (!classify_rom_ext(fname, k)) continue;

        RomEntry r;
        r.kind         = k;
        r.filename     = fname;
        r.display_name = strip_ext(fname);
        r.full_path    = std::string(dir_path) + "/" + fname;
        s_roms.push_back(std::move(r));
    }
    closedir(dir);
}

void scan_roms(void)
{
    s_roms.clear();
    if (!emu_hal::sd_is_mounted()) return;

    ensure_dir("/sdcard/roms");
    ensure_dir(kRomDirSms);
    ensure_dir(kRomDirGg);
    ensure_dir("/sdcard/saves");
    ensure_dir(kSaveDir);

    scan_dir_roms(kRomDirSms);
    scan_dir_roms(kRomDirGg);
    scan_dir_roms(kRomDirSg);

    std::sort(s_roms.begin(), s_roms.end(), [](const RomEntry &a, const RomEntry &b) {
        if (a.kind != b.kind) return static_cast<int>(a.kind) < static_cast<int>(b.kind);
        return a.display_name < b.display_name;
    });
    ESP_LOGI(kTag, "Encontradas %u ROMs SMS/GG/SG", (unsigned)s_roms.size());
}

void load_sram_if_exists(void)
{
    if (!cart.sram || s_cur_rom_base.empty()) return;
    std::string path = make_save_path(".sav");
    FILE *f = fopen(path.c_str(), "rb");
    if (f) {
        fread(cart.sram, 1, 0x8000, f);
        fclose(f);
        ESP_LOGI(kTag, "SRAM carregada: %s", path.c_str());
    }
}

void save_sram_if_dirty(void)
{
    if (!cart.sram || s_cur_rom_base.empty()) return;
    // Grava apenas se houver dados na SRAM (evita criar .sav vazio para jogos sem bateria)
    bool has_data = false;
    for (int i = 0; i < 0x8000; i++) {
        if (cart.sram[i] != 0) { has_data = true; break; }
    }
    if (!has_data) return;

    std::string path = make_save_path(".sav");
    FILE *f = fopen(path.c_str(), "wb");
    if (f) {
        fwrite(cart.sram, 1, 0x8000, f);
        fclose(f);
        ESP_LOGI(kTag, "SRAM salva: %s", path.c_str());
    }
}

// ============================================================
// PIPELINE DE VIDEO: 2x (GG 320x288) E 1,25x (SMS 320x240/280)
// ============================================================
inline void IRAM_ATTR expand_line_1to2(const uint8_t *src, uint16_t *dst)
{
    const uint16_t *pal = s_pal_be;
    for (int i = 0; i < 160; i++) {
        uint16_t c = pal[src[i]];
        dst[0] = c;
        dst[1] = c;
        dst += 2;
    }
}

inline void IRAM_ATTR expand_line_4to5(const uint8_t *src, uint16_t *dst)
{
    const uint16_t *pal = s_pal_be;
    for (int i = 0; i < 256; i += 4) {
        uint16_t p0 = pal[src[i + 0]];
        uint16_t p1 = pal[src[i + 1]];
        uint16_t p2 = pal[src[i + 2]];
        uint16_t p3 = pal[src[i + 3]];
        dst[0] = p0;
        dst[1] = p1;
        dst[2] = p1;
        dst[3] = p2;
        dst[4] = p3;
        dst += 5;
    }
}

void compute_active_geometry(void)
{
    int vw = bitmap.viewport.w;
    int vh = bitmap.viewport.h;

    if (IS_GG || vw == 160) {
        s_is_gg_mode = true;
        s_vid_h      = 288; // 144 * 2
        s_vid_y      = 40;  // 40..328 (par)
    } else if (vh >= 224) {
        s_is_gg_mode = false;
        s_vid_h      = 280; // 224 * 5 / 4
        s_vid_y      = 44;  // 44..324 (par)
    } else {
        s_is_gg_mode = false;
        s_vid_h      = 240; // 192 * 5 / 4
        s_vid_y      = 64;  // 64..304 (par)
    }
}

void sms_blit_frame(void)
{
    if (!bitmap.data || !s_dma_buf[0] || !s_dma_buf[1]) return;

    render_copy_palette(s_pal_be);

    const uint8_t *base = bitmap.data + bitmap.viewport.x;
    const int pitch     = bitmap.pitch;

    if (s_is_gg_mode) {
        // Game Gear: 160x144 -> 320x288 (18 fatias de 8 -> 16 linhas)
        constexpr int kSlices = 144 / 8;
        for (int slice = 0; slice < kSlices; slice++) {
            uint16_t *out = s_dma_buf[s_dma_idx];
            s_dma_idx ^= 1;

            int sy_base = slice * 8;
            uint16_t *dst_row = out;
            for (int r = 0; r < 8; r++) {
                expand_line_1to2(base + (sy_base + r) * pitch, dst_row);
                memcpy(dst_row + kDstW, dst_row, kDstW * sizeof(uint16_t));
                dst_row += kDstW * 2;
            }

            int y0 = s_vid_y + slice * 16;
            emu_hal::display_draw_bitmap(kVideoX, y0, kVideoX + kDstW, y0 + 16, out);
        }
    } else {
        // Master System / SG-1000: 256x192 -> 320x240 ou 256x224 -> 320x280
        int src_h   = (s_vid_h == 280) ? 224 : 192;
        int crop_y  = (bitmap.viewport.h > src_h) ? ((bitmap.viewport.h - src_h) / 2) : 0;
        int slices  = src_h / 16;

        for (int slice = 0; slice < slices; slice++) {
            uint16_t *out = s_dma_buf[s_dma_idx];
            s_dma_idx ^= 1;

            int sy_base = crop_y + slice * 16;
            uint16_t *dst_row = out;

            // 4 grupos de 4 linhas -> 4 grupos de 5 linhas (= 20 linhas por fatia)
            for (int g = 0; g < 4; g++) {
                int sy = sy_base + g * 4;
                expand_line_4to5(base + (sy + 0) * pitch, dst_row);
                dst_row += kDstW;

                expand_line_4to5(base + (sy + 1) * pitch, dst_row);
                memcpy(dst_row + kDstW, dst_row, kDstW * sizeof(uint16_t));
                dst_row += kDstW * 2;

                expand_line_4to5(base + (sy + 2) * pitch, dst_row);
                dst_row += kDstW;

                expand_line_4to5(base + (sy + 3) * pitch, dst_row);
                dst_row += kDstW;
            }

            int y0 = s_vid_y + slice * 20;
            emu_hal::display_draw_bitmap(kVideoX, y0, kVideoX + kDstW, y0 + 20, out);
        }
    }
}

// ============================================================
// TASKS: AUDIO (CORE 0), MULTI-TOUCH (CORE 0) E EMULACAO (CORE 1)
// ============================================================
void audio_task_fn(void *)
{
    int16_t chunk[512];
    while (s_running.load(std::memory_order_relaxed)) {
        if (s_paused.load(std::memory_order_relaxed)) {
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }
        size_t n = xStreamBufferReceive(s_audio_sb, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        if (n > 0) {
            emu_hal::audio_write(chunk, n, 40);
        }
    }
    s_audio_task = nullptr;
    vTaskDelete(nullptr);
}

void input_poll_task_fn(void *)
{
    EmuTouchPoint pts[5];
    bool prev_menu = false;

    while (s_running.load(std::memory_order_relaxed)) {
        if (emu_hal::poll_menu_hw_button()) {
            s_menu_req.store(true);
        }

        if (s_paused.load(std::memory_order_relaxed)) {
            s_pad_mask.store(0);
            s_sys_mask.store(0);
            prev_menu = false;
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }

        uint8_t n = emu_hal::touch_read_multi(pts, 5);
        uint8_t pmask = 0;
        uint8_t smask = 0;
        bool menu_hit = false;

        for (uint8_t i = 0; i < n; i++) {
            int tx = pts[i].x;
            int ty = pts[i].y;

            // Barra superior: SELECT/PAUSE | MENU | START/PAUSE (y < 40)
            if (ty < 40) {
                if (tx < 152) {
                    smask |= IS_GG ? INPUT_PAUSE : INPUT_START;
                } else if (tx <= 258) {
                    menu_hit = true;
                } else {
                    smask |= IS_GG ? INPUT_START : INPUT_PAUSE;
                }
                continue;
            }

            // Controles abaixo do video (y >= 330)
            if (ty >= 330) {
                if (tx < 195) {
                    int dx = tx - 98;
                    int dy = ty - 418;
                    if (dx < -18)      pmask |= INPUT_LEFT;
                    else if (dx > 18)  pmask |= INPUT_RIGHT;
                    if (dy < -18)      pmask |= INPUT_UP;
                    else if (dy > 18)  pmask |= INPUT_DOWN;
                } else {
                    // Botao 1 (256, 444) e Botao 2 (344, 392)
                    int d1x = tx - 256, d1y = ty - 444;
                    int d2x = tx - 344, d2y = ty - 392;
                    bool hit_1 = (d1x * d1x + d1y * d1y) <= (50 * 50);
                    bool hit_2 = (d2x * d2x + d2y * d2y) <= (50 * 50);
                    if (hit_1) pmask |= INPUT_BUTTON1;
                    if (hit_2) pmask |= INPUT_BUTTON2;
                    if (!hit_1 && !hit_2) {
                        if (tx >= 300) pmask |= INPUT_BUTTON2;
                        else           pmask |= INPUT_BUTTON1;
                    }
                }
            }
        }

        if (menu_hit && !prev_menu) {
            s_menu_req.store(true);
        }
        prev_menu = menu_hit;
        s_pad_mask.store(pmask, std::memory_order_relaxed);
        s_sys_mask.store(smask, std::memory_order_relaxed);
        vTaskDelay(pdMS_TO_TICKS(8));
    }

    s_input_task = nullptr;
    vTaskDelete(nullptr);
}

void emu_task_fn(void *)
{
    int16_t audio_tmp[1600];
    int64_t next_frame_us = esp_timer_get_time();
    int skip_frames = 0;

    while (s_running.load(std::memory_order_relaxed)) {
        if (s_paused.load(std::memory_order_relaxed)) {
            next_frame_us = esp_timer_get_time();
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        int fps = (sms.display == DISPLAY_NTSC) ? FPS_NTSC : FPS_PAL;
        if (fps <= 0) fps = 60;
        int64_t frame_us = 1000000LL / fps;

        input.pad[0] = s_pad_mask.load(std::memory_order_relaxed);
        input.pad[1] = 0;
        input.system = s_sys_mask.load(std::memory_order_relaxed);

        bool draw = (skip_frames == 0);
        system_frame(draw ? 0 : 1);

        if (draw) {
            if (bitmap.viewport.changed) {
                bitmap.viewport.changed = 0;
                compute_active_geometry();
            }
            sms_blit_frame();
        }

        // Mixa streams L/R do SN76489 com ganho 2,75x e clamping em int16
        if (s_audio_sb && snd.sample_count > 0 && snd.stream[0] && snd.stream[1]) {
            size_t frames = static_cast<size_t>(snd.sample_count);
            if (frames > 800) frames = 800;

            int vol = s_volume_pct;
            if (vol <= 0) {
                memset(audio_tmp, 0, frames * 2 * sizeof(int16_t));
            } else {
                const int gain = (275 * vol) / 100; // 275 = ganho 2.75x em 100%
                for (size_t i = 0; i < frames; i++) {
                    int32_t l = (static_cast<int32_t>(snd.stream[0][i]) * gain) / 100;
                    int32_t r = (static_cast<int32_t>(snd.stream[1][i]) * gain) / 100;
                    audio_tmp[i * 2 + 0] = static_cast<int16_t>(std::clamp<int32_t>(l, -32768, 32767));
                    audio_tmp[i * 2 + 1] = static_cast<int16_t>(std::clamp<int32_t>(r, -32768, 32767));
                }
            }
            xStreamBufferSend(s_audio_sb, audio_tmp,
                              frames * 2 * sizeof(int16_t),
                              pdMS_TO_TICKS(18));
        }

        next_frame_us += frame_us;
        int64_t now_us = esp_timer_get_time();
        int64_t rem_us = next_frame_us - now_us;

        if (rem_us > 1500) {
            vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(rem_us / 1000)));
            skip_frames = 0;
        } else if (rem_us < -frame_us) {
            if (skip_frames == 0) skip_frames = 1;
            if (rem_us < -frame_us * 3) next_frame_us = now_us;
        } else if (skip_frames > 0) {
            skip_frames--;
        }
    }

    emu_hal::display_wait_flush();
    s_emu_task = nullptr;
    vTaskDelete(nullptr);
}

// ============================================================
// UI LVGL: TELA DE ROMS + TELA DE JOGO + MENU DE PAUSA
// ============================================================
void make_pill_visual(lv_obj_t *parent, int x, int y, int w, int h, const char *txt, uint32_t col)
{
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_set_pos(box, x, y);
    lv_obj_set_size(box, w, h);
    lv_obj_set_style_radius(box, h / 2, 0);
    lv_obj_set_style_bg_color(box, lv_color_hex(col), 0);
    lv_obj_set_style_border_color(box, lv_color_hex(0x475569), 0);
    lv_obj_set_style_border_width(box, 1, 0);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_clear_flag(box, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    lv_obj_t *l = lv_label_create(box);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
}

void make_round_visual(lv_obj_t *parent, int cx, int cy, int diam, const char *txt, uint32_t col)
{
    lv_obj_t *btn = lv_obj_create(parent);
    lv_obj_set_pos(btn, cx - diam / 2, cy - diam / 2);
    lv_obj_set_size(btn, diam, diam);
    lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(col), 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x93C5FD), 0);
    lv_obj_set_style_border_width(btn, 2, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_clear_flag(btn, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    lv_obj_t *l = lv_label_create(btn);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
}

void build_menu_screen(void)
{
    if (!emu_hal::display_lock(500)) return;

    lv_obj_t *old = s_scr_menu;
    s_scr_menu = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(s_scr_menu, lv_color_black(), 0);
    lv_obj_clear_flag(s_scr_menu, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *hdr = lv_label_create(s_scr_menu);
    lv_label_set_text(hdr, "SMS / GG Emu");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(hdr, lv_color_hex(0x3B82F6), 0);
    lv_obj_align(hdr, LV_ALIGN_TOP_MID, 0, 14);

    lv_obj_t *sub = lv_label_create(s_scr_menu);
    char sbuf[72];
    snprintf(sbuf, sizeof(sbuf), "/roms/sms e /roms/gg  |  Bat: %u%%",
             (unsigned)emu_hal::get_battery_percent());
    lv_label_set_text(sub, sbuf);
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(sub, lv_color_hex(0x94A3B8), 0);
    lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 42);

    lv_obj_t *list = lv_obj_create(s_scr_menu);
    lv_obj_set_size(list, 376, 366);
    lv_obj_align(list, LV_ALIGN_TOP_MID, 0, 68);
    lv_obj_set_style_bg_opa(list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(list, 0, 0);
    lv_obj_set_style_pad_all(list, 4, 0);
    lv_obj_set_style_pad_row(list, 8, 0);
    lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);

    if (s_roms.empty()) {
        lv_obj_t *hint = lv_label_create(list);
        lv_label_set_text(hint,
            "Nenhuma ROM .sms / .gg / .sg encontrada.\n"
            "Copie ROMs para /sdcard/roms/sms/ ou /sdcard/roms/gg/.");
        lv_obj_set_style_text_font(hint, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(hint, lv_color_hex(0x94A3B8), 0);
        lv_label_set_long_mode(hint, LV_LABEL_LONG_WRAP);
        lv_obj_set_width(hint, 352);
    } else {
        for (size_t i = 0; i < s_roms.size(); i++) {
            lv_obj_t *btn = lv_button_create(list);
            lv_obj_set_size(btn, lv_pct(100), 50);
            lv_obj_set_style_radius(btn, 12, 0);
            lv_obj_set_style_bg_color(btn, lv_color_hex(0x111827), 0);
            lv_obj_set_style_border_color(btn, lv_color_hex(0x1E293B), 0);
            lv_obj_set_style_border_width(btn, 1, 0);
            lv_obj_set_user_data(btn, reinterpret_cast<void *>(i));
            lv_obj_add_event_cb(btn, [](lv_event_t *e) {
                auto idx = reinterpret_cast<size_t>(
                    lv_obj_get_user_data(static_cast<lv_obj_t *>(lv_event_get_target(e))));
                emu_hal::haptic_click();
                s_launch_idx.store(static_cast<int>(idx));
            }, LV_EVENT_CLICKED, nullptr);

            std::string label_txt = std::string(kind_tag(s_roms[i].kind)) + s_roms[i].display_name;
            lv_obj_t *l = lv_label_create(btn);
            lv_label_set_text(l, label_txt.c_str());
            lv_obj_set_style_text_font(l, &lv_font_montserrat_16, 0);
            lv_obj_set_style_text_color(l, lv_color_white(), 0);
            lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
            lv_obj_set_width(l, 336);
            lv_obj_align(l, LV_ALIGN_LEFT_MID, 6, 0);
        }
    }

    lv_obj_t *btn_exit = lv_button_create(s_scr_menu);
    lv_obj_set_size(btn_exit, 316, 44);
    lv_obj_align(btn_exit, LV_ALIGN_BOTTOM_MID, 0, -24);
    lv_obj_set_style_radius(btn_exit, 12, 0);
    lv_obj_set_style_bg_color(btn_exit, lv_color_hex(0x334155), 0);
    lv_obj_add_event_cb(btn_exit, [](lv_event_t *) {
        s_exit_factory.store(true);
    }, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *el = lv_label_create(btn_exit);
    lv_label_set_text(el, LV_SYMBOL_LEFT " Voltar ao Factory OS");
    lv_obj_set_style_text_font(el, &lv_font_montserrat_16, 0);
    lv_obj_center(el);

    lv_screen_load(s_scr_menu);
    if (old) lv_obj_delete(old);
    emu_hal::display_unlock();
}

void set_pause_status(const char *msg)
{
    if (s_lbl_status) lv_label_set_text(s_lbl_status, msg);
}

void resume_game_from_pause(void)
{
    if (!emu_hal::display_lock(300)) return;
    if (s_pause_ov) lv_obj_add_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);
    emu_hal::display_unlock();

    emu_hal::display_pause_lvgl(true);
    sms_blit_frame();
    s_paused.store(false);
}

void open_pause_menu(void)
{
    s_paused.store(true);
    vTaskDelay(pdMS_TO_TICKS(30));
    emu_hal::display_wait_flush();
    if (s_audio_sb) xStreamBufferReset(s_audio_sb);

    emu_hal::display_pause_lvgl(false);
    if (emu_hal::display_lock(300)) {
        if (s_lbl_vol) lv_label_set_text_fmt(s_lbl_vol, "Volume: %d%%", s_volume_pct);
        if (s_lbl_pal) lv_label_set_text_fmt(s_lbl_pal, "Paleta TMS: %d/3", s_tms_pal + 1);
        set_pause_status("Jogo pausado");
        if (s_pause_ov) lv_obj_remove_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);
        emu_hal::display_unlock();
    }
}

void build_play_screen(void)
{
    if (!emu_hal::display_lock(500)) return;

    lv_obj_t *old = s_scr_play;
    s_scr_play = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(s_scr_play, lv_color_black(), 0);
    lv_obj_clear_flag(s_scr_play, LV_OBJ_FLAG_SCROLLABLE);

    // Moldura fina ao redor da janela ativa (GG 320x288 ou SMS 320x240/280)
    lv_obj_t *frame = lv_obj_create(s_scr_play);
    lv_obj_set_pos(frame, kVideoX - 2, s_vid_y - 2);
    lv_obj_set_size(frame, kDstW + 4, s_vid_h + 4);
    lv_obj_set_style_bg_color(frame, lv_color_black(), 0);
    lv_obj_set_style_border_color(frame, lv_color_hex(0x334155), 0);
    lv_obj_set_style_border_width(frame, 1, 0);
    lv_obj_set_style_radius(frame, 0, 0);
    lv_obj_clear_flag(frame, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    // Barra superior: esquerda | MENU | direita (START no GG, PAUSE no SMS)
    make_pill_visual(s_scr_play, 50,  8, 96, 26, s_is_gg_mode ? "AUX" : "START", 0x1E293B);
    make_pill_visual(s_scr_play, 157, 8, 96, 26, "MENU",                         0x1D4ED8);
    make_pill_visual(s_scr_play, 264, 8, 96, 26, s_is_gg_mode ? "START" : "PAUSE", 0x1E293B);

    // D-Pad visual ampliado (centro 98, 418)
    lv_obj_t *dp_h = lv_obj_create(s_scr_play);
    lv_obj_set_pos(dp_h, 98 - 66, 418 - 22);
    lv_obj_set_size(dp_h, 132, 44);
    lv_obj_set_style_radius(dp_h, 8, 0);
    lv_obj_set_style_bg_color(dp_h, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_color(dp_h, lv_color_hex(0x475569), 0);
    lv_obj_set_style_border_width(dp_h, 2, 0);
    lv_obj_clear_flag(dp_h, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    lv_obj_t *dp_v = lv_obj_create(s_scr_play);
    lv_obj_set_pos(dp_v, 98 - 22, 418 - 66);
    lv_obj_set_size(dp_v, 44, 132);
    lv_obj_set_style_radius(dp_v, 8, 0);
    lv_obj_set_style_bg_color(dp_v, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_color(dp_v, lv_color_hex(0x475569), 0);
    lv_obj_set_style_border_width(dp_v, 2, 0);
    lv_obj_clear_flag(dp_v, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    // Botoes 1 e 2 no estilo Master System / Game Gear
    make_round_visual(s_scr_play, 256, 444, 70, "1", 0x1E40AF);
    make_round_visual(s_scr_play, 344, 392, 70, "2", 0x2563EB);

    // Overlay de Pausa
    s_pause_ov = lv_obj_create(s_scr_play);
    lv_obj_set_size(s_pause_ov, 340, 412);
    lv_obj_center(s_pause_ov);
    lv_obj_set_style_bg_color(s_pause_ov, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_border_color(s_pause_ov, lv_color_hex(0x3B82F6), 0);
    lv_obj_set_style_border_width(s_pause_ov, 2, 0);
    lv_obj_set_style_radius(s_pause_ov, 18, 0);
    lv_obj_set_style_pad_all(s_pause_ov, 12, 0);
    lv_obj_set_style_pad_row(s_pause_ov, 6, 0);
    lv_obj_set_flex_flow(s_pause_ov, LV_FLEX_FLOW_COLUMN);
    lv_obj_add_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);

    s_lbl_status = lv_label_create(s_pause_ov);
    lv_label_set_text(s_lbl_status, "Jogo pausado");
    lv_obj_set_style_text_font(s_lbl_status, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_status, lv_color_hex(0x60A5FA), 0);

    auto add_pbtn = [&](const char *txt, uint32_t col, lv_event_cb_t cb) -> lv_obj_t * {
        lv_obj_t *b = lv_button_create(s_pause_ov);
        lv_obj_set_size(b, lv_pct(100), 38);
        lv_obj_set_style_radius(b, 10, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(col), 0);
        lv_obj_set_style_shadow_width(b, 0, 0);
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, nullptr);
        lv_obj_t *l = lv_label_create(b);
        lv_label_set_text(l, txt);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_center(l);
        return l;
    };

    add_pbtn("Continuar", 0x059669, [](lv_event_t *) {
        resume_game_from_pause();
    });

    s_lbl_vol = add_pbtn("Volume: 75%", 0x1E293B, [](lv_event_t *) {
        s_volume_pct = (s_volume_pct + 25) % 125;
        if (s_lbl_vol) lv_label_set_text_fmt(s_lbl_vol, "Volume: %d%%", s_volume_pct);
    });

    s_lbl_pal = add_pbtn("Paleta TMS: 1/3", 0x1E293B, [](lv_event_t *) {
        s_tms_pal = (s_tms_pal + 1) % 3;
        option.tms_pal = static_cast<uint8>(s_tms_pal);
        for (int i = 0; i < PALETTE_SIZE; i++) palette_sync(i);
        if (s_lbl_pal) lv_label_set_text_fmt(s_lbl_pal, "Paleta TMS: %d/3", s_tms_pal + 1);
    });

    add_pbtn("Salvar Estado", 0x0284C7, [](lv_event_t *) {
        save_sram_if_dirty();
        std::string p = make_save_path(".sta");
        FILE *f = fopen(p.c_str(), "wb");
        if (f) {
            system_save_state(f);
            fclose(f);
            set_pause_status("Estado salvo!");
        } else {
            set_pause_status("Falha ao salvar");
        }
    });

    add_pbtn("Carregar Estado", 0x4F46E5, [](lv_event_t *) {
        std::string p = make_save_path(".sta");
        FILE *f = fopen(p.c_str(), "rb");
        if (f) {
            system_load_state(f);
            fclose(f);
            for (int i = 0; i < PALETTE_SIZE; i++) palette_sync(i);
            set_pause_status("Estado carregado!");
        } else {
            set_pause_status("Sem estado salvo");
        }
    });

    add_pbtn("Resetar Jogo", 0x475569, [](lv_event_t *) {
        system_reset();
        resume_game_from_pause();
    });

    add_pbtn("Trocar ROM", 0x92400E, [](lv_event_t *) {
        s_exit_game.store(true);
    });

    add_pbtn("Voltar ao Factory OS", 0x991B1B, [](lv_event_t *) {
        s_exit_game.store(true);
        s_exit_factory.store(true);
    });

    lv_screen_load(s_scr_play);
    if (old) lv_obj_delete(old);
    emu_hal::display_unlock();
}

// ============================================================
// CICLO DE VIDA DA SESSAO DE JOGO
// ============================================================
void stop_game_session(void)
{
    s_running.store(false);
    s_paused.store(false);

    while (s_emu_task || s_audio_task || s_input_task) {
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    emu_hal::display_pause_lvgl(false);
    emu_hal::audio_stop();

    if (s_audio_sb) {
        vStreamBufferDelete(s_audio_sb);
        s_audio_sb = nullptr;
    }

    if (s_emu_loaded) {
        save_sram_if_dirty();
        system_poweroff();
        system_shutdown();
        s_emu_loaded = false;
    }
}

bool start_game_session(const RomEntry &rom)
{
    s_cur_rom_base = rom.display_name;
    s_exit_game.store(false);
    s_menu_req.store(false);
    s_pad_mask.store(0);
    s_sys_mask.store(0);

    // Aloca framebuffer 8-bit do SMSPlus e buffers DMA de fatia (2 x 12,8 KB)
    if (!s_sms_vidbuf) {
        size_t vb_sz = static_cast<size_t>(SMS_WIDTH * SMS_HEIGHT);
        s_sms_vidbuf = static_cast<uint8_t *>(
            heap_caps_calloc(1, vb_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (!s_sms_vidbuf) {
            s_sms_vidbuf = static_cast<uint8_t *>(
                heap_caps_calloc(1, vb_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        }
    }
    for (int i = 0; i < 2; i++) {
        if (!s_dma_buf[i]) {
            s_dma_buf[i] = static_cast<uint16_t *>(
                heap_caps_calloc(kDstW * kMaxSliceH, sizeof(uint16_t),
                                 MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        }
    }
    if (!s_sms_vidbuf || !s_dma_buf[0] || !s_dma_buf[1]) {
        ESP_LOGE(kTag, "Memoria insuficiente para buffers de video");
        return false;
    }

    memset(s_sms_vidbuf, 0, static_cast<size_t>(SMS_WIDTH * SMS_HEIGHT));

    system_reset_config();
    option.sndrate  = kAudioRate;
    option.overscan = 0;
    option.extra_gg = 0;
    option.tms_pal  = static_cast<uint8>(s_tms_pal);
    option.console  = (rom.kind == RomKind::SG) ? 5 : 0;

    if (!load_rom_file(rom.full_path.c_str())) {
        ESP_LOGE(kTag, "load_rom_file falhou: %s", rom.full_path.c_str());
        return false;
    }

    bitmap.width  = SMS_WIDTH;
    bitmap.height = SMS_HEIGHT;
    bitmap.pitch  = SMS_WIDTH;
    bitmap.data   = s_sms_vidbuf;

    load_sram_if_exists();
    system_poweron();
    s_emu_loaded = true;

    compute_active_geometry();

    s_audio_sb = xStreamBufferCreate(kAudioBufBytes, 512);
    emu_hal::audio_start(kAudioRate);

    build_play_screen();
    emu_hal::display_pause_lvgl(true);

    s_paused.store(false);
    s_running.store(true);

    xTaskCreatePinnedToCore(audio_task_fn,      "sms_audio", 4096, nullptr, 5, &s_audio_task, 0);
    xTaskCreatePinnedToCore(input_poll_task_fn, "sms_input", 4096, nullptr, 4, &s_input_task, 0);
    xTaskCreatePinnedToCore(emu_task_fn,        "sms_emu",   8192, nullptr, 5, &s_emu_task,   1);

    ESP_LOGI(kTag, "SMSPlus rodando: %s (%dx%d, %d Hz)",
             rom.display_name.c_str(), bitmap.viewport.w, bitmap.viewport.h,
             (sms.display == DISPLAY_NTSC) ? FPS_NTSC : FPS_PAL);
    return true;
}

} // namespace

extern "C" void app_main(void)
{
    emu_hal::arm_factory_fallback_boot();

    ESP_LOGI(kTag, "Iniciando apt_sms...");
    if (!emu_hal::init()) {
        emu_hal::reboot_to_factory();
    }

    apt_splash::SplashScreen splash;
    if (emu_hal::display_lock(500)) {
        splash.show({
            .app_id          = "sms",
            .title           = "SMS / GG Emu",
            .subtitle        = "Master System & Game Gear",
            .fallback_symbol = LV_SYMBOL_PLAY,
            .accent_hex      = 0x3B82F6,
            .min_duration_ms = 1300,
        });
        emu_hal::display_unlock();
    }

    scan_roms();
    splash.waitRemaining();
    build_menu_screen();
    if (emu_hal::display_lock(300)) {
        splash.cleanup();
        emu_hal::display_unlock();
    }

    while (true) {
        if (s_exit_factory.load() && !s_running.load()) {
            emu_hal::reboot_to_factory();
        }

        int launch = s_launch_idx.exchange(-1);
        if (launch >= 0 && launch < static_cast<int>(s_roms.size())) {
            if (!start_game_session(s_roms[launch])) {
                build_menu_screen();
            }
        }

        if (s_running.load()) {
            if (s_menu_req.exchange(false)) {
                if (s_paused.load()) resume_game_from_pause();
                else                 open_pause_menu();
            }
            if (s_exit_game.exchange(false)) {
                stop_game_session();
                if (s_exit_factory.load()) {
                    emu_hal::reboot_to_factory();
                }
                scan_roms();
                build_menu_screen();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}