/*
 * ui.h - LVGL waveform UI for the Tab5 x DL16 terminal (1280x720
 * landscape). See DESIGN.md section 8.
 *
 * The waveform is rendered into a PSRAM canvas buffer by direct
 * RGB565 pixel writes (min/max decimation per pixel column), which
 * keeps redraw cost proportional to the stored data, not to the
 * number of LVGL draw operations. A cursor-free copy of the render
 * is kept so cursor drags only need a memcpy plus two lines.
 *
 * Clean-room code (project-original).
 */
#ifndef TAB5_DL16_UI_H
#define TAB5_DL16_UI_H

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Build the screen on the given display (already started and
 * rotated to landscape by the caller). Must be called with the
 * LVGL lock held (bsp_display_lock()).
 */
void ui_init(lv_display_t *disp);

#ifdef __cplusplus
}
#endif

#endif /* TAB5_DL16_UI_H */
