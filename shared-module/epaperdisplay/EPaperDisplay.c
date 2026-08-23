// This file is part of the CircuitPython project: https://circuitpython.org
//
// SPDX-FileCopyrightText: Copyright (c) 2019 Scott Shawcroft for Adafruit Industries
//
// SPDX-License-Identifier: MIT

#include "shared-bindings/epaperdisplay/EPaperDisplay.h"

#include "py/gc.h"
#include "py/runtime.h"
#include "shared/runtime/interrupt_char.h"
#include "shared-bindings/displayio/ColorConverter.h"
#include "shared-bindings/microcontroller/Pin.h"
#include "shared-bindings/time/__init__.h"
#include "shared-module/displayio/__init__.h"
#include "supervisor/shared/display.h"
#include "supervisor/shared/tick.h"

#if CIRCUITPY_TINYUSB
#include "supervisor/usb.h"
#endif

#include <stdint.h>
#include <string.h>

#define DELAY 0x80

void common_hal_epaperdisplay_epaperdisplay_construct(epaperdisplay_epaperdisplay_obj_t *self,
    const epaperdisplay_construct_args_t *args) {
    uint16_t color_depth = 1;
    bool core_grayscale = true;
    if (args->highlight_color != 0x000000) {
        self->core.colorspace.tricolor = true;
        self->core.colorspace.tricolor_hue = displayio_colorconverter_compute_hue(args->highlight_color);
    } else {
        self->core.colorspace.tricolor = false;
    }
    if (args->highlight_color != 0x000000 && args->highlight_color2 != 0x000000) {
        self->core.colorspace.tricolor = false;
        self->core.colorspace.fourcolor = true;
        self->core.colorspace.fourcolor_hue = displayio_colorconverter_compute_hue(args->highlight_color2);
    } else {
        self->core.colorspace.fourcolor = false;
    }
    self->acep = args->acep || args->spectra6;
    self->core.colorspace.sixcolor = args->spectra6;
    self->core.colorspace.sevencolor = args->acep;
    bool grayscale = args->grayscale;
    if (self->acep) {
        color_depth = 4; // bits. 7 colors + clean
        grayscale = false;
        core_grayscale = false;
    }
    if ((args->highlight_color != 0x000000 || args->highlight_color2 != 0x000000) && args->write_color_ram_command == NO_COMMAND) {
        color_depth = 2;
        core_grayscale = false;
        grayscale = false;
    }

    displayio_display_core_construct(&self->core, args->width, args->height, args->rotation, color_depth, core_grayscale, true, 1, true, true);
    displayio_display_bus_construct(&self->bus, args->bus, args->ram_width, args->ram_height,
        args->colstart, args->rowstart,
        args->set_column_window_command, args->set_row_window_command, args->set_current_column_command, args->set_current_row_command,
        false /* data_as_commands */, args->always_toggle_chip_select,
        false /* SH1107_addressing */, args->address_little_endian);

    self->write_black_ram_command = args->write_black_ram_command;
    self->black_bits_inverted = args->black_bits_inverted;
    self->write_color_ram_command = args->write_color_ram_command;
    self->color_bits_inverted = args->color_bits_inverted;
    self->refresh_time = args->refresh_time * 1000;
    self->busy_state = args->busy_state;
    self->refreshing = false;
    self->milliseconds_per_frame = args->seconds_per_frame * 1000;
    self->chip_select = args->always_toggle_chip_select ? CHIP_SELECT_TOGGLE_EVERY_BYTE : CHIP_SELECT_UNTOUCHED;
    self->grayscale = grayscale;

    self->start_sequence = args->start_sequence;
    self->start_sequence_len = args->start_sequence_len;
    self->start_up_time_ms = args->start_up_time * 1000;
    self->stop_sequence = args->stop_sequence;
    self->stop_sequence_len = args->stop_sequence_len;
    self->refresh_sequence = args->refresh_sequence;
    self->refresh_sequence_len = args->refresh_sequence_len;

    // Fast update support
    self->fast_mode = args->fast_mode;
    self->fast_start_sequence = args->fast_start_sequence;
    self->fast_start_sequence_len = args->fast_start_sequence_len;
    self->fast_milliseconds_per_frame = args->fast_seconds_per_frame * 1000;
    self->last_fast_refresh = 0;
    if (args->fast_mode) {
        self->frame_buffer_size = (args->ram_width * args->ram_height) / 8;
        // Use m_malloc_without_collect to avoid triggering a GC cycle during
        // construction while start/stop/refresh buffer pointers are still only
        // on the C stack. GC tracking is handled via collect_ptrs().
        self->previous_frame_buffer = m_malloc_without_collect(self->frame_buffer_size);
        memset(self->previous_frame_buffer, 0, self->frame_buffer_size);
    } else {
        self->frame_buffer_size = 0;
        self->previous_frame_buffer = NULL;
    }

    self->busy.base.type = &mp_type_NoneType;
    self->two_byte_sequence_length = args->two_byte_sequence_length;
    if (args->busy_pin != NULL) {
        self->busy.base.type = &digitalio_digitalinout_type;
        common_hal_digitalio_digitalinout_construct(&self->busy, args->busy_pin);
        common_hal_never_reset_pin(args->busy_pin);
    }

    // Clear the color memory if it isn't in use.
    if (args->highlight_color == 0x00 && args->highlight_color2 == 0x00 && args->write_color_ram_command != NO_COMMAND) {
        // TODO: Clear
    }

    // Set the group after initialization otherwise we may send pixels while we delay in
    // initialization.
    common_hal_epaperdisplay_epaperdisplay_set_root_group(self, &circuitpython_splash);
}

bool common_hal_epaperdisplay_epaperdisplay_set_root_group(epaperdisplay_epaperdisplay_obj_t *self, displayio_group_t *root_group) {
    return displayio_display_core_set_root_group(&self->core, root_group);
}

static const displayio_area_t *epaperdisplay_epaperdisplay_get_refresh_areas(epaperdisplay_epaperdisplay_obj_t *self) {
    if (self->core.full_refresh) {
        self->core.area.next = NULL;
        return &self->core.area;
    }
    const displayio_area_t *first_area = NULL;
    if (self->core.current_group != NULL) {
        first_area = displayio_group_get_refresh_areas(self->core.current_group, NULL);
    }
    if (first_area != NULL && self->bus.row_command == NO_COMMAND) {
        // Do a full refresh if the display doesn't support partial updates.
        self->core.area.next = NULL;
        return &self->core.area;
    }
    return first_area;
}

uint16_t common_hal_epaperdisplay_epaperdisplay_get_width(epaperdisplay_epaperdisplay_obj_t *self) {
    return displayio_display_core_get_width(&self->core);
}

uint16_t common_hal_epaperdisplay_epaperdisplay_get_height(epaperdisplay_epaperdisplay_obj_t *self) {
    return displayio_display_core_get_height(&self->core);
}

static void wait_for_busy(epaperdisplay_epaperdisplay_obj_t *self) {
    if (self->busy.base.type == &mp_type_NoneType) {
        return;
    }
    while (common_hal_digitalio_digitalinout_get_value(&self->busy) == self->busy_state &&
           !mp_hal_is_interrupted()) {
        RUN_BACKGROUND_TASKS;
    }
}

static void send_command_sequence(epaperdisplay_epaperdisplay_obj_t *self,
    bool should_wait_for_busy, const uint8_t *sequence, uint32_t sequence_len) {
    uint32_t i = 0;
    while (i < sequence_len) {
        const uint8_t *cmd = sequence + i;
        uint8_t data_size = *(cmd + 1);
        bool delay = (data_size & DELAY) != 0;
        const uint8_t *data = cmd + 2;
        data_size &= ~DELAY;
        if (self->two_byte_sequence_length) {
            data_size = ((data_size & ~DELAY) << 8) + *(cmd + 2);
            data = cmd + 3;
        }
        while (!displayio_display_bus_begin_transaction(&self->bus) &&
               !mp_hal_is_interrupted()) {
            RUN_BACKGROUND_TASKS;
        }
        self->bus.send(self->bus.bus, DISPLAY_COMMAND, self->chip_select, cmd, 1);
        self->bus.send(self->bus.bus, DISPLAY_DATA, self->chip_select, data, data_size);
        displayio_display_bus_end_transaction(&self->bus);
        uint16_t delay_length_ms = 0;
        if (delay) {
            data_size++;
            delay_length_ms = *(cmd + 1 + data_size + self->two_byte_sequence_length);
            if (delay_length_ms == 255) {
                delay_length_ms = 500;
            }
        }
        common_hal_time_delay_ms(delay_length_ms);
        if (should_wait_for_busy) {
            wait_for_busy(self);
        }
        if (mp_hal_is_interrupted()) {
            return;
        }
        i += 2 + data_size;
        if (self->two_byte_sequence_length) {
            i++;
        }
    }
}

void epaperdisplay_epaperdisplay_change_refresh_mode_parameters(epaperdisplay_epaperdisplay_obj_t *self,
    mp_buffer_info_t *start_sequence, float seconds_per_frame) {
    self->start_sequence = (uint8_t *)start_sequence->buf;
    self->start_sequence_len = start_sequence->len;
    self->milliseconds_per_frame = seconds_per_frame * 1000;
}

static void epaperdisplay_epaperdisplay_start_refresh(epaperdisplay_epaperdisplay_obj_t *self) {
    if (!displayio_display_bus_is_free(&self->bus)) {
        // Can't acquire display bus; skip updating this display. Try next display.
        return;
    }
    if (!displayio_display_core_start_refresh(&self->core)) {
        // Refresh on this display already in progress.
        return;
    }

    // run start sequence
    self->bus.bus_reset(self->bus.bus);

    common_hal_time_delay_ms(self->start_up_time_ms);

    send_command_sequence(self, true, self->start_sequence, self->start_sequence_len);
    if (mp_hal_is_interrupted()) {
        return;
    }
}

uint32_t common_hal_epaperdisplay_epaperdisplay_get_time_to_refresh(epaperdisplay_epaperdisplay_obj_t *self) {
    if (self->core.last_refresh == 0) {
        return 0;
    }
    // Refresh at seconds per frame rate.
    uint32_t elapsed_time = supervisor_ticks_ms64() - self->core.last_refresh;
    if (elapsed_time > self->milliseconds_per_frame) {
        return 0;
    }
    return self->milliseconds_per_frame - elapsed_time;
}

static void epaperdisplay_epaperdisplay_finish_refresh(epaperdisplay_epaperdisplay_obj_t *self) {
    // Actually refresh the display now that all pixel RAM has been updated.
    send_command_sequence(self, false, self->refresh_sequence, self->refresh_sequence_len);

    supervisor_enable_tick();
    self->refreshing = true;

    displayio_display_core_finish_refresh(&self->core);
}

mp_obj_t common_hal_epaperdisplay_epaperdisplay_get_bus(epaperdisplay_epaperdisplay_obj_t *self) {
    return self->bus.bus;
}

void common_hal_epaperdisplay_epaperdisplay_set_rotation(epaperdisplay_epaperdisplay_obj_t *self, int rotation) {
    bool transposed = (self->core.rotation == 90 || self->core.rotation == 270);
    bool will_transposed = (rotation == 90 || rotation == 270);
    if (transposed != will_transposed) {
        int tmp = self->core.width;
        self->core.width = self->core.height;
        self->core.height = tmp;
    }
    displayio_display_core_set_rotation(&self->core, rotation);
    if (self == &displays[0].epaper_display) {
        supervisor_stop_terminal();
        supervisor_start_terminal(self->core.width, self->core.height);
    }
    if (self->core.current_group != NULL) {
        displayio_group_update_transform(self->core.current_group, &self->core.transform);
    }
}

uint16_t common_hal_epaperdisplay_epaperdisplay_get_rotation(epaperdisplay_epaperdisplay_obj_t *self) {
    return self->core.rotation;
}

mp_obj_t common_hal_epaperdisplay_epaperdisplay_get_root_group(epaperdisplay_epaperdisplay_obj_t *self) {
    if (self->core.current_group == NULL) {
        return mp_const_none;
    }
    return self->core.current_group;
}

static bool epaperdisplay_epaperdisplay_refresh_area(epaperdisplay_epaperdisplay_obj_t *self, const displayio_area_t *area) {
    uint16_t buffer_size = 128; // In uint32_ts

    displayio_area_t clipped;
    // Clip the area to the display by overlapping the areas. If there is no overlap then we're done.
    if (!displayio_display_core_clip_area(&self->core, area, &clipped)) {
        return true;
    }
    uint16_t subrectangles = 1;
    uint16_t rows_per_buffer = displayio_area_height(&clipped);
    uint8_t pixels_per_word = (sizeof(uint32_t) * 8) / self->core.colorspace.depth;
    uint16_t pixels_per_buffer = displayio_area_size(&clipped);
    if (displayio_area_size(&clipped) > buffer_size * pixels_per_word) {
        rows_per_buffer = buffer_size * pixels_per_word / displayio_area_width(&clipped);
        if (rows_per_buffer == 0) {
            rows_per_buffer = 1;
        }
        subrectangles = displayio_area_height(&clipped) / rows_per_buffer;
        if (displayio_area_height(&clipped) % rows_per_buffer != 0) {
            subrectangles++;
        }
        pixels_per_buffer = rows_per_buffer * displayio_area_width(&clipped);
        buffer_size = pixels_per_buffer / pixels_per_word;
        if (pixels_per_buffer % pixels_per_word) {
            buffer_size += 1;
        }
    }

    // Allocated and shared as a uint32_t array so the compiler knows the
    // alignment everywhere.
    uint32_t buffer[buffer_size];
    volatile uint32_t mask_length = (pixels_per_buffer / 32) + 1;
    uint32_t mask[mask_length];

    uint8_t passes = 1;
    if (self->write_color_ram_command != NO_COMMAND) {
        passes = 2;
    }
    // Track byte offset into previous_frame_buffer for fast-mode capture during pass 0.
    // Only used when fast_mode=true; zero overhead otherwise.
    uint32_t pb_offset = 0;
    for (uint8_t pass = 0; pass < passes; pass++) {
        uint16_t remaining_rows = displayio_area_height(&clipped);

        if (self->bus.row_command != NO_COMMAND) {
            displayio_display_bus_set_region_to_update(&self->bus, &self->core, &clipped);
        }

        uint8_t write_command = self->write_black_ram_command;
        if (pass == 1) {
            write_command = self->write_color_ram_command;
        }
        if (!displayio_display_bus_begin_transaction(&self->bus)) {
            // Display bus not available now.
            return false;
        }
        self->bus.send(self->bus.bus, DISPLAY_COMMAND, self->chip_select, &write_command, 1);
        displayio_display_bus_end_transaction(&self->bus);

        for (uint16_t j = 0; j < subrectangles; j++) {
            displayio_area_t subrectangle = {
                .x1 = clipped.x1,
                .y1 = clipped.y1 + rows_per_buffer * j,
                .x2 = clipped.x2,
                .y2 = clipped.y1 + rows_per_buffer * (j + 1)
            };
            if (remaining_rows < rows_per_buffer) {
                subrectangle.y2 = subrectangle.y1 + remaining_rows;
            }
            remaining_rows -= rows_per_buffer;


            uint16_t subrectangle_size_bytes = displayio_area_size(&subrectangle) / (8 / self->core.colorspace.depth);

            memset(mask, 0, mask_length * sizeof(mask[0]));
            memset(buffer, 0, buffer_size * sizeof(buffer[0]));

            if (!self->acep) {
                self->core.colorspace.grayscale = true;
                self->core.colorspace.grayscale_bit = 7;
            }
            if (pass == 1) {
                if (self->grayscale) { // 4-color grayscale
                    self->core.colorspace.grayscale_bit = 6;
                    displayio_display_core_fill_area(&self->core, &subrectangle, mask, buffer);
                } else if (self->core.colorspace.tricolor) {
                    self->core.colorspace.grayscale = false;
                    displayio_display_core_fill_area(&self->core, &subrectangle, mask, buffer);
                } else if (self->core.colorspace.sixcolor || self->core.colorspace.sevencolor) {
                    displayio_display_core_fill_area(&self->core, &subrectangle, mask, buffer);
                }
            } else {
                displayio_display_core_fill_area(&self->core, &subrectangle, mask, buffer);
            }

            // Invert it all.
            if ((pass == 1 && self->color_bits_inverted) ||
                (pass == 0 && self->black_bits_inverted)) {
                for (uint16_t k = 0; k < buffer_size; k++) {
                    buffer[k] = ~buffer[k];
                }
            }

            if (!displayio_display_bus_begin_transaction(&self->bus)) {
                // Can't acquire display bus; skip the rest of the data. Try next display.
                return false;
            }
            self->bus.send(self->bus.bus, DISPLAY_DATA, self->chip_select, (uint8_t *)buffer, subrectangle_size_bytes);
            displayio_display_bus_end_transaction(&self->bus);

            // When fast_mode is enabled, capture pass-0 (new frame) bytes into
            // previous_frame_buffer. On the next fast_refresh() this becomes DTM1
            // (the OLD frame = what is currently on screen).
            if (pass == 0 && self->fast_mode && self->previous_frame_buffer != NULL) {
                memcpy(self->previous_frame_buffer + pb_offset,
                    (uint8_t *)buffer, subrectangle_size_bytes);
                pb_offset += subrectangle_size_bytes;
            }

            // Run background tasks so they can run during an explicit refresh.
            // Auto-refresh won't run background tasks here because it is a background task itself.
            RUN_BACKGROUND_TASKS;

            // Run USB background tasks so they can run during an implicit refresh.
            #if CIRCUITPY_TINYUSB
            usb_background();
            #endif
        }
        // Belt-and-suspenders: if the rendered area was smaller than frame_buffer_size,
        // zero-fill the tail so no stale bytes remain as old-frame content.
        if (pass == 0 && self->fast_mode && self->previous_frame_buffer != NULL) {
            if (pb_offset < self->frame_buffer_size) {
                memset(self->previous_frame_buffer + pb_offset, 0,
                    self->frame_buffer_size - pb_offset);
            }
        }
    }

    return true;
}

static bool _clean_area(epaperdisplay_epaperdisplay_obj_t *self) {
    uint16_t width = displayio_display_core_get_width(&self->core);
    uint16_t height = displayio_display_core_get_height(&self->core);

    uint8_t buffer[width / 2];
    memset(buffer, 0x77, width / 2);

    uint8_t write_command = self->write_black_ram_command;
    if (displayio_display_bus_begin_transaction(&self->bus)) {
        return false;
    }
    self->bus.send(self->bus.bus, DISPLAY_COMMAND, self->chip_select, &write_command, 1);
    displayio_display_bus_end_transaction(&self->bus);

    for (uint16_t j = 0; j < height; j++) {
        if (!displayio_display_bus_begin_transaction(&self->bus)) {
            // Can't acquire display bus; skip the rest of the data. Try next display.
            return false;
        }
        self->bus.send(self->bus.bus, DISPLAY_DATA, self->chip_select, buffer, width / 2);
        displayio_display_bus_end_transaction(&self->bus);

        // TODO(tannewt): Make refresh displays faster so we don't starve other
        // background tasks.
        #if CIRCUITPY_TINYUSB
        usb_background();
        #endif
    }

    return true;
}

bool common_hal_epaperdisplay_epaperdisplay_refresh(epaperdisplay_epaperdisplay_obj_t *self) {

    if (self->refreshing && self->busy.base.type == &digitalio_digitalinout_type) {
        if (common_hal_digitalio_digitalinout_get_value(&self->busy) != self->busy_state) {
            supervisor_disable_tick();
            self->refreshing = false;
            // Run stop sequence but don't wait for busy because busy is set when sleeping.
            send_command_sequence(self, false, self->stop_sequence, self->stop_sequence_len);
        } else {
            return false;
        }
    }
    if (self->core.current_group == NULL) {
        return true;
    }
    // Refresh at seconds per frame rate.
    if (common_hal_epaperdisplay_epaperdisplay_get_time_to_refresh(self) > 0) {
        return false;
    }
    if (!displayio_display_bus_is_free(&self->bus)) {
        // Can't acquire display bus; skip updating this display. Try next display.
        return false;
    }
    const displayio_area_t *current_area = epaperdisplay_epaperdisplay_get_refresh_areas(self);
    if (current_area == NULL) {
        return true;
    }
    if (self->acep) {
        epaperdisplay_epaperdisplay_start_refresh(self);
        _clean_area(self);
        epaperdisplay_epaperdisplay_finish_refresh(self);
        while (self->refreshing && !mp_hal_is_interrupted()) {
            RUN_BACKGROUND_TASKS;
        }
    }
    if (mp_hal_is_interrupted()) {
        return false;
    }

    epaperdisplay_epaperdisplay_start_refresh(self);
    while (current_area != NULL) {
        epaperdisplay_epaperdisplay_refresh_area(self, current_area);
        current_area = current_area->next;
    }
    epaperdisplay_epaperdisplay_finish_refresh(self);
    return true;
}

void epaperdisplay_epaperdisplay_background(epaperdisplay_epaperdisplay_obj_t *self) {
    if (self->refreshing) {
        bool refresh_done = false;
        if (self->busy.base.type == &digitalio_digitalinout_type) {
            bool busy = common_hal_digitalio_digitalinout_get_value(&self->busy);
            refresh_done = busy != self->busy_state;
        } else {
            refresh_done = supervisor_ticks_ms64() - self->core.last_refresh > self->refresh_time;
        }
        if (refresh_done) {
            supervisor_disable_tick();
            self->refreshing = false;
            // Run stop sequence but don't wait for busy because busy is set when sleeping.
            send_command_sequence(self, false, self->stop_sequence, self->stop_sequence_len);
        }
    }
}

bool common_hal_epaperdisplay_epaperdisplay_get_busy(epaperdisplay_epaperdisplay_obj_t *self) {
    epaperdisplay_epaperdisplay_background(self);
    return self->refreshing;
}

void release_epaperdisplay(epaperdisplay_epaperdisplay_obj_t *self) {
    if (self->refreshing) {
        wait_for_busy(self);
        supervisor_disable_tick();
        self->refreshing = false;
        // Run stop sequence but don't wait for busy because busy is set when sleeping.
        send_command_sequence(self, false, self->stop_sequence, self->stop_sequence_len);
    }

    release_display_core(&self->core);
    if (self->busy.base.type == &digitalio_digitalinout_type) {
        common_hal_digitalio_digitalinout_deinit(&self->busy);
    }
}

void epaperdisplay_epaperdisplay_reset(epaperdisplay_epaperdisplay_obj_t *self) {
    displayio_display_core_set_root_group(&self->core, &circuitpython_splash);
    self->core.full_refresh = true;
}

// ---------------------------------------------------------------------------
// Fast update (partial refresh)
//
// Sends DTM1 (old frame, from previous_frame_buffer) and DTM2 (new frame,
// rendered inline from the current displayio group) to the COG, then triggers
// the fast refresh waveform.
//
// Key design note: full_area MUST use self->core.area.x2/y2 (the post-rotation
// coordinate space set by displayio_display_core_set_rotation), NOT
// core.width/core.height. For rotation=270 with a 264x176 display,
// core.area = {0,0,176,264} while core.width=264, core.height=176. Using
// core.width/height clips the rendering to only 176x176 (66% of frame).
// ---------------------------------------------------------------------------
static bool epaperdisplay_epaperdisplay_fast_refresh_area(
    epaperdisplay_epaperdisplay_obj_t *self, const displayio_area_t *area) {

    uint16_t buffer_size = 128; // uint32_ts
    displayio_area_t clipped;
    if (!displayio_display_core_clip_area(&self->core, area, &clipped)) {
        return true;
    }

    uint16_t rows_per_buffer = displayio_area_height(&clipped);
    uint8_t pixels_per_word = (sizeof(uint32_t) * 8) / self->core.colorspace.depth;
    uint16_t pixels_per_buffer = displayio_area_size(&clipped);
    uint16_t subrectangles = 1;

    if (displayio_area_size(&clipped) > buffer_size * pixels_per_word) {
        rows_per_buffer = buffer_size * pixels_per_word / displayio_area_width(&clipped);
        if (rows_per_buffer == 0) {
            rows_per_buffer = 1;
        }
        subrectangles = displayio_area_height(&clipped) / rows_per_buffer;
        if (displayio_area_height(&clipped) % rows_per_buffer != 0) {
            subrectangles++;
        }
        pixels_per_buffer = rows_per_buffer * displayio_area_width(&clipped);
        buffer_size = pixels_per_buffer / pixels_per_word;
        if (pixels_per_buffer % pixels_per_word) {
            buffer_size += 1;
        }
    }

    uint32_t buffer[buffer_size];
    volatile uint32_t mask_length = (pixels_per_buffer / 32) + 1;
    uint32_t mask[mask_length];

    // CDI: modify before loading image data (required for KS-0C s_flag50 path).
    static const uint8_t cdi_before_data[] = {0x50, 0x01, 0x27};
    send_command_sequence(self, false, cdi_before_data, sizeof(cdi_before_data));
    if (mp_hal_is_interrupted()) {
        return false;
    }

    // DTM1 (0x10) = OLD frame — sent from previous_frame_buffer in subrectangle-
    // sized chunks. Chunk size = rows_per_buffer rows × row-width bytes, which
    // is naturally row-aligned because full_area uses core.area (correct coord space).
    uint8_t dtm1_cmd = (uint8_t)self->write_black_ram_command;
    uint16_t chunk_size = (uint16_t)(rows_per_buffer *
        (uint32_t)displayio_area_width(&clipped) /
        (8 / self->core.colorspace.depth));
    if (chunk_size == 0) { chunk_size = 1; }
    while (!displayio_display_bus_begin_transaction(&self->bus) && !mp_hal_is_interrupted()) {
        RUN_BACKGROUND_TASKS;
    }
    self->bus.send(self->bus.bus, DISPLAY_COMMAND, self->chip_select, &dtm1_cmd, 1);
    displayio_display_bus_end_transaction(&self->bus);
    {
        uint16_t remaining = self->frame_buffer_size;
        uint32_t offset = 0;
        while (remaining > 0 && !mp_hal_is_interrupted()) {
            uint16_t send_size = (remaining > chunk_size) ? chunk_size : remaining;
            if (!displayio_display_bus_begin_transaction(&self->bus)) {
                return false;
            }
            self->bus.send(self->bus.bus, DISPLAY_DATA, self->chip_select,
                self->previous_frame_buffer + offset, send_size);
            displayio_display_bus_end_transaction(&self->bus);
            offset    += send_size;
            remaining -= send_size;
        }
    }
    if (mp_hal_is_interrupted()) {
        return false;
    }

    // DTM2 (0x13) = NEW frame — rendered inline, sent, and captured into
    // previous_frame_buffer for the next fast_refresh() DTM1.
    uint8_t dtm2_cmd = (uint8_t)self->write_color_ram_command;
    while (!displayio_display_bus_begin_transaction(&self->bus) && !mp_hal_is_interrupted()) {
        RUN_BACKGROUND_TASKS;
    }
    self->bus.send(self->bus.bus, DISPLAY_COMMAND, self->chip_select, &dtm2_cmd, 1);
    displayio_display_bus_end_transaction(&self->bus);

    uint16_t remaining_rows = displayio_area_height(&clipped);
    uint32_t pb_offset = 0;

    for (uint16_t j = 0; j < subrectangles; j++) {
        displayio_area_t subrectangle = {
            .x1 = clipped.x1,
            .y1 = clipped.y1 + rows_per_buffer * j,
            .x2 = clipped.x2,
            .y2 = clipped.y1 + rows_per_buffer * (j + 1)
        };
        if (remaining_rows < rows_per_buffer) {
            subrectangle.y2 = subrectangle.y1 + remaining_rows;
        }
        remaining_rows -= rows_per_buffer;

        uint16_t sub_bytes =
            displayio_area_size(&subrectangle) / (8 / self->core.colorspace.depth);

        memset(mask,   0, mask_length * sizeof(mask[0]));
        memset(buffer, 0, buffer_size * sizeof(buffer[0]));

        self->core.colorspace.grayscale = true;
        self->core.colorspace.grayscale_bit = 7;
        displayio_display_core_fill_area(&self->core, &subrectangle, mask, buffer);

        if (self->black_bits_inverted) {
            for (uint16_t k = 0; k < buffer_size; k++) {
                buffer[k] = ~buffer[k];
            }
        }

        if (!displayio_display_bus_begin_transaction(&self->bus)) {
            return false;
        }
        self->bus.send(self->bus.bus, DISPLAY_DATA, self->chip_select,
            (uint8_t *)buffer, sub_bytes);
        displayio_display_bus_end_transaction(&self->bus);

        memcpy(self->previous_frame_buffer + pb_offset, (uint8_t *)buffer, sub_bytes);
        pb_offset += sub_bytes;

        RUN_BACKGROUND_TASKS;
        #if CIRCUITPY_TINYUSB
        usb_background();
        #endif
        if (mp_hal_is_interrupted()) {
            return false;
        }
    }

    if (pb_offset < self->frame_buffer_size) {
        memset(self->previous_frame_buffer + pb_offset, 0,
            self->frame_buffer_size - pb_offset);
    }

    // CDI: restore after data loading.
    static const uint8_t cdi_after_data[] = {0x50, 0x01, 0x07};
    send_command_sequence(self, false, cdi_after_data, sizeof(cdi_after_data));

    return true;
}

// Performs a fast (partial) refresh:
//   1. Sends the fast start sequence (no hardware reset, no soft reset).
//   2. Sends previous_frame_buffer as DTM1 (what is currently on screen).
//   3. Renders the current displayio state, sends it as DTM2, and captures
//      it into previous_frame_buffer for the next call.
//   4. Triggers the display refresh sequence.
//
// Rate-limited by fast_milliseconds_per_frame against last_fast_refresh, which
// is a separate timestamp from core.last_refresh. This means:
//   - A prior normal refresh() does NOT block fast_refresh() (different clocks).
//   - A prior fast_refresh() DOES block the next fast_refresh() until
//     fast_milliseconds_per_frame has elapsed.
//   - After any refresh (normal or fast), core.last_refresh is updated, so
//     normal refresh() remains gated by its full seconds_per_frame window.
bool common_hal_epaperdisplay_epaperdisplay_fast_refresh(
    epaperdisplay_epaperdisplay_obj_t *self) {

    if (!self->fast_mode || self->previous_frame_buffer == NULL) {
        mp_raise_RuntimeError(MP_ERROR_TEXT("fast_mode not enabled at construction"));
        return false;
    }

    // Mirror the current_group guard from normal refresh().
    if (self->core.current_group == NULL) {
        return true;
    }

    // If a prior refresh is still in progress, check whether it has finished.
    if (self->refreshing && self->busy.base.type == &digitalio_digitalinout_type) {
        if (common_hal_digitalio_digitalinout_get_value(&self->busy) != self->busy_state) {
            supervisor_disable_tick();
            self->refreshing = false;
            send_command_sequence(self, false, self->stop_sequence, self->stop_sequence_len);
        } else {
            return false; // still busy
        }
    }

    // Rate-limit using last_fast_refresh, NOT core.last_refresh.
    // Using core.last_refresh here would block fast_refresh() for seconds_per_frame
    // (40 s) after any normal refresh() call.
    if (self->last_fast_refresh != 0) {
        uint32_t elapsed = (uint32_t)(supervisor_ticks_ms64() - self->last_fast_refresh);
        if (elapsed < self->fast_milliseconds_per_frame) {
            return false;
        }
    }

    if (!displayio_display_bus_is_free(&self->bus)) {
        return false;
    }
    // Sets refresh_in_progress=true and updates core.last_refresh (which governs
    // normal refresh() rate limiting — intentional, you should not normal-refresh
    // immediately after a fast one either).
    if (!displayio_display_core_start_refresh(&self->core)) {
        return false;
    }

    // IMPORTANT: bus_reset() IS required before fast update.
    // Confirmed by Pervasive_Wide_Small.cpp: updateFast() calls COG_reset() (hardware reset)
    // before COG_initial(UPDATE_FAST), identical to the normal update path.
    // We cannot call epaperdisplay_epaperdisplay_start_refresh() here because that
    // function sends self->start_sequence; instead we inline the reset + fast sequence.
    self->bus.bus_reset(self->bus.bus);
    common_hal_time_delay_ms(self->start_up_time_ms);
    send_command_sequence(self, true, self->fast_start_sequence, self->fast_start_sequence_len);
    if (mp_hal_is_interrupted()) {
        return false;
    }

    // DTM1: send previous frame (what is currently visible on screen)
    uint8_t dtm1_cmd = (uint8_t)self->write_black_ram_command;
    while (!displayio_display_bus_begin_transaction(&self->bus) && !mp_hal_is_interrupted()) {
        RUN_BACKGROUND_TASKS;
    }
    self->bus.send(self->bus.bus, DISPLAY_COMMAND, self->chip_select, &dtm1_cmd, 1);
    self->bus.send(self->bus.bus, DISPLAY_DATA,    self->chip_select,
        self->previous_frame_buffer, self->frame_buffer_size);
    displayio_display_bus_end_transaction(&self->bus);
    if (mp_hal_is_interrupted()) {
        return false;
    }

    // DTM2: render new frame, send to display, capture into previous_frame_buffer
    // Use core.area (the post-rotation coordinate space) as the full area.
    // core.area is set by displayio_display_core_set_rotation() and correctly
    // reflects the usable coordinate range after rotation. For rotation=270
    // with a 264x176 logical display, core.area = {0,0,176,264} — NOT
    // {0,0,264,176}. Using core.width/core.height directly clips to only
    // 176x176 (66% of the frame), which is the root cause of the 30%
    // partial-update bug. Normal refresh() passes &self->core.area for
    // exactly this reason.
    displayio_area_t full_area = {0, 0, self->core.area.x2, self->core.area.y2};
    if (!epaperdisplay_epaperdisplay_fast_refresh_area(self, &full_area)) {
        return false;
    }
    if (mp_hal_is_interrupted()) {
        return false;
    }

    // Trigger the display update.
    // Same refresh sequence as normal update (0x04 power-on DC/DC + 0x12 display refresh)
    // confirmed by Pervasive_Wide_Small.cpp COG_update() default path.
    send_command_sequence(self, false, self->refresh_sequence, self->refresh_sequence_len);

    supervisor_enable_tick();
    self->refreshing = true;
    self->last_fast_refresh = supervisor_ticks_ms64();
    displayio_display_core_finish_refresh(&self->core);

    return true;
}

// ---------------------------------------------------------------------------

void epaperdisplay_epaperdisplay_collect_ptrs(epaperdisplay_epaperdisplay_obj_t *self) {
    displayio_display_core_collect_ptrs(&self->core);
    displayio_display_bus_collect_ptrs(&self->bus);
    gc_collect_ptr((void *)self->start_sequence);
    gc_collect_ptr((void *)self->stop_sequence);
    gc_collect_ptr((void *)self->refresh_sequence);
    if (self->fast_mode) {
        gc_collect_ptr((void *)self->previous_frame_buffer);
        gc_collect_ptr((void *)self->fast_start_sequence);
    }
}

size_t maybe_refresh_epaperdisplay(void) {
    for (uint8_t i = 0; i < CIRCUITPY_DISPLAY_LIMIT; i++) {
        if (displays[i].epaper_display.base.type != &epaperdisplay_epaperdisplay_type ||
            displays[i].epaper_display.core.current_group != &circuitpython_splash) {
            // Skip regular displays and those not showing the splash.
            continue;
        }
        epaperdisplay_epaperdisplay_obj_t *display = &displays[i].epaper_display;
        size_t time_to_refresh = common_hal_epaperdisplay_epaperdisplay_get_time_to_refresh(display);
        if (time_to_refresh > 0) {
            return time_to_refresh;
        }
        if (common_hal_epaperdisplay_epaperdisplay_refresh(display)) {
            return 0;
        }
        // If we could refresh but it failed, then we want to retry.
        return 1;
    }
    // Return 0 if no ePaper displays are available to pretend it was updated.
    return 0;
}
