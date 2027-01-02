/*
	Copyright 2023 Benjamin Vedder	benjamin@vedder.se
	Copyright 2023 Joel Svensson    svenssonjoel@yahoo.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <malloc.h>

#include "eval_cps.h"
#include "main.h"
#include "lispif.h"
#include "commands.h"
#include "buffer.h"
#include "lispbm.h"
#include "mempools.h"
#include "flash_helper.h"
#include "lbm_prof.h"
#include "esp_timer.h"
#include "utils.h"
#include "lbm_image.h"
#include "esp_partition.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_task_wdt.h"

#ifdef HW_USE_NAV
#include "lispif_nav_extensions.h"
#endif

#define GC_STACK_SIZE			160
#define PRINT_STACK_SIZE		128
#ifndef EXTENSION_STORAGE_SIZE
#define EXTENSION_STORAGE_SIZE	461
#endif
// Keep package slots separate from built-ins and hardware-specific extensions.
#ifndef PACKAGE_EXTENSION_STORAGE_SIZE
#define PACKAGE_EXTENSION_STORAGE_SIZE 50
#endif
#ifndef USER_EXTENSION_STORAGE_SIZE
#define USER_EXTENSION_STORAGE_SIZE 0
#endif
#define PROF_DATA_NUM			30
#define EXT_LOAD_CALLBACK_LEN	10

static size_t heap_size = 0;
static size_t mem_size = 0;
static size_t bitmap_size = 0;

static lbm_cons_t *heap;
static uint32_t *memory_array;
static uint32_t *bitmap_array;
static lbm_extension_t extension_storage[EXTENSION_STORAGE_SIZE + PACKAGE_EXTENSION_STORAGE_SIZE + USER_EXTENSION_STORAGE_SIZE];

static bool string_tok_valid = false;
static volatile lbm_uint *image_ptr = 0;
static int image_max_ind = 0;

static TaskHandle_t eval_task = 0;
static volatile bool lisp_thd_running = false;
static SemaphoreHandle_t lbm_mutex;

static int repl_cid = -1;
static int main_cid = -1;
static lbm_cid repl_cid_for_buffer = -1;
static char *repl_buffer = 0;
static volatile TickType_t repl_time = 0;
static int restart_cnt = 0;

static esp_timer_handle_t prof_timer;
static void prof_timer_callback(void* arg);
static lbm_prof_t prof_data[PROF_DATA_NUM];
static volatile bool prof_running = false;
const esp_timer_create_args_t periodic_timer_args = {
		.callback = &prof_timer_callback,
};

// Extension load callbacks
void(*ext_load_callbacks[EXT_LOAD_CALLBACK_LEN])(bool) = {0};

/*
 * TODO:
 * - Do not restart LBM after wdt reboot?
 */

// Private functions
static void sleep_callback(uint32_t us);
static bool image_write(uint32_t w, int32_t ix, bool const_heap);
static void eval_thread(void *arg);

// Global
extern lbm_const_heap_t *lbm_const_heap_state;

#define LBM_MEMORY_SIZE_KB(kb) LBM_MEMORY_SIZE_64BYTES_TIMES_X((kb * 16))
#define LBM_BITMAP_SIZE_KB(kb) LBM_MEMORY_BITMAP_SIZE((kb * 16))

#if CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31
#define LBM_PSRAM_HEAP_BYTES   (4096 * 64)
#define LBM_PSRAM_MEMORY_KB    2048
#define LBM_PSRAM_BITMAP_KB    2048
#else
#define LBM_PSRAM_HEAP_BYTES   (4096 * 16)
#define LBM_PSRAM_MEMORY_KB    512
#define LBM_PSRAM_BITMAP_KB    512
#endif


void lispif_init(void) {
#ifndef CONFIG_SPIRAM
#ifdef CONFIG_IDF_TARGET_ESP32S3
	heap_size = (4096 + 512);
	mem_size = LBM_MEMORY_SIZE_KB(48);
	bitmap_size = LBM_BITMAP_SIZE_KB(48);
#elif CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32C3 || CONFIG_IDF_TARGET_ESP32C6
	heap_size = (2048 + 512);
	mem_size = LBM_MEMORY_SIZE_KB(32);
	bitmap_size = LBM_BITMAP_SIZE_KB(32);
#elif CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31
	heap_size = (4096 + 512);
	mem_size = LBM_MEMORY_SIZE_KB(32);
	bitmap_size = LBM_BITMAP_SIZE_KB(32);
#else
	#error "Unsupported target"
#endif

	if (backup.config.wifi_mode == WIFI_MODE_DISABLED &&
			backup.config.ble_mode == BLE_MODE_DISABLED &&
			backup.config.ble_mode_lbm == BLE_MODE_LBM_DISABLED) {
		heap_size *= 2;
	#ifdef CONFIG_IDF_TARGET_ESP32
		mem_size = LBM_MEMORY_SIZE_KB(64);
		bitmap_size = LBM_BITMAP_SIZE_KB(64);
	#else
		mem_size = LBM_MEMORY_SIZE_KB(86);
		bitmap_size = LBM_BITMAP_SIZE_KB(86);
	#endif
	} else if (backup.config.wifi_mode == WIFI_MODE_DISABLED ||
			(backup.config.ble_mode == BLE_MODE_DISABLED &&
			backup.config.ble_mode_lbm == BLE_MODE_LBM_DISABLED)) {
	#ifdef CONFIG_IDF_TARGET_ESP32
		heap_size = backup.config.wifi_mode == WIFI_MODE_DISABLED ? 5120 : 3840;
		mem_size = LBM_MEMORY_SIZE_KB(52);
		bitmap_size = LBM_BITMAP_SIZE_KB(52);
	#else
		heap_size *= 2;
		mem_size = LBM_MEMORY_SIZE_KB(64);
		bitmap_size = LBM_BITMAP_SIZE_KB(64);
	#endif
	}

	// Lets the hardware config set the LispBM heap size (cons cells) and
	// memory size (KB) regardless of the Wi-Fi and BLE modes. Used when the
	// smaller NimBLE stack leaves enough RAM for a bigger heap than the
	// defaults above.
#ifdef HW_LBM_HEAP_SIZE
	heap_size = HW_LBM_HEAP_SIZE;
#endif
#ifdef HW_LBM_MEMORY_KB
	mem_size = LBM_MEMORY_SIZE_KB(HW_LBM_MEMORY_KB);
	bitmap_size = LBM_BITMAP_SIZE_KB(HW_LBM_MEMORY_KB);
#endif

#endif

#ifdef CONFIG_SPIRAM
	heap_size = LBM_PSRAM_HEAP_BYTES / sizeof(lbm_cons_t);
	heap = heap_caps_aligned_alloc(8, heap_size * sizeof(lbm_cons_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	mem_size = LBM_MEMORY_SIZE_KB(LBM_PSRAM_MEMORY_KB);
	bitmap_size = LBM_BITMAP_SIZE_KB(LBM_PSRAM_BITMAP_KB);
	memory_array = heap_caps_malloc(mem_size * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	bitmap_array = heap_caps_malloc(bitmap_size * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
	memory_array = heap_caps_malloc(mem_size * sizeof(uint32_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
	bitmap_array = heap_caps_malloc(bitmap_size * sizeof(uint32_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
	heap = memalign(8, heap_size * sizeof(lbm_cons_t));
#endif

	if (!heap || !memory_array || !bitmap_array) {
		commands_printf_lisp("LispBM malloc failed: heap=%p mem=%p bmp=%p (free heap: %u)",
				heap, memory_array, bitmap_array,
				(unsigned)esp_get_free_heap_size());
	}

	lbm_mutex = xSemaphoreCreateMutex();
	lispif_restart(false, true);

#ifdef LBM_USE_TIME_QUOTA
	lbm_set_eval_time_quota(2000);
#else
	lbm_set_eval_step_quota(50);
#endif
}

int lispif_get_restart_cnt(void) {
	return restart_cnt;
}

void lispif_lock_lbm(void) {
	xSemaphoreTake(lbm_mutex, portMAX_DELAY);
}

void lispif_unlock_lbm(void) {
	xSemaphoreGive(lbm_mutex);
}

static void print_ctx_info(eval_context_t *ctx, void *arg1, void *arg2) {
	(void) arg1;
	(void) arg2;

	char output[128];

	int print_ret = lbm_print_value(output, sizeof(output), ctx->r);

	commands_printf_lisp("--------------------------------");
	commands_printf_lisp("ContextID: %u", ctx->id);

	if (ctx->name) {
		commands_printf_lisp("Context Name: %s", ctx->name);
	}

	commands_printf_lisp("Stack SP: %u",  ctx->K.sp);
	commands_printf_lisp("Stack SP max: %u", lbm_get_max_stack(&ctx->K));
	commands_printf_lisp("Result%s: %s", print_ret ? "" : " (trunc)", output);
}

static uint8_t *stats_buffer;
static int32_t stats_ind;

// Looking up the name of a symbol is slow, so go through the names instead of the variables.
static void stats_vt_it(const char *name) {
	lbm_uint id;
	lbm_value value;

	if (stats_ind > 300 || (name[0] != 'v' && name[0] != 'V') || (name[1] != 't' && name[1] != 'T')) {
		return;
	}

	if (lbm_get_symbol_by_name(name, &id) && lbm_global_env_lookup(&value, lbm_enc_sym(id)) && lbm_is_number(value)) {
		strcpy((char*)(stats_buffer + stats_ind), name);
		stats_ind += strlen(name) + 1;
		buffer_append_float32_auto(stats_buffer, lbm_dec_as_float(value), &stats_ind);
	}
}

static void sym_it(const char *str) {
	bool sym_name_flash = lbm_symbol_in_flash((char *)str);
	bool sym_entry_flash = lbm_symbol_list_entry_in_flash((char *)str);
	commands_printf_lisp("[Name: %s, Entry: %s]: %s\n",
			sym_name_flash ? "FLASH" : "L_MEM",
					sym_entry_flash ? "FLASH" : "L_MEM",
							str);
}

static void prof_timer_callback(void* arg) {
	(void)arg;
	lbm_prof_sample();
}

static bool pause_eval(uint32_t num_free, uint32_t timeout_ms) {
	if (!lisp_thd_running) {
		return false;
	}
	
	int timeout_cnt = timeout_ms;

	if (num_free > 0) {
		lbm_pause_eval_with_gc(num_free);
	} else {
		lbm_pause_eval();
	}

	while (lbm_get_eval_state() != EVAL_CPS_STATE_PAUSED && timeout_cnt > 0) {
		vTaskDelay(1 / portTICK_PERIOD_MS);
		timeout_cnt--;
	}

	return timeout_cnt > 0;
}

void lispif_process_cmd(unsigned char *data, unsigned int len,
		void(*reply_func)(unsigned char *data, unsigned int len)) {
	COMM_PACKET_ID packet_id;

	packet_id = data[0];
	data++;
	len--;

	switch (packet_id) {
	case COMM_LISP_SET_RUNNING: {
		bool ok = false;
		bool running = data[0];

		if (!running) {
			ok = pause_eval(0, 2000);
		} else {
			ok = lispif_restart(true, true);
		}

		int32_t ind = 0;
		uint8_t send_buffer[50];
		send_buffer[ind++] = packet_id;
		send_buffer[ind++] = ok;
		reply_func(send_buffer, ind);
	} break;


	case COMM_LISP_GET_STATS: {
		float cpu_use = 0.0;
		float heap_use = 0.0;
		float mem_use = 0.0;

		if (lisp_thd_running) {
			uint32_t timeTot = 0;
#ifdef portALT_GET_RUN_TIME_COUNTER_VALUE
			portALT_GET_RUN_TIME_COUNTER_VALUE( timeTot );
#else
			timeTot = portGET_RUN_TIME_COUNTER_VALUE();
#endif
			if (timeTot > 0) {
				TaskStatus_t stat;
				vTaskGetInfo(eval_task, &stat, pdFALSE, 0);
				static uint32_t time_last = 0;
				static uint32_t time_task_last = 0;
				cpu_use = 100.0 * (float)(stat.ulRunTimeCounter - time_task_last) / (float)(timeTot - time_last);
				time_last = timeTot;
				time_task_last = stat.ulRunTimeCounter;
			} else {
				cpu_use = 11.0;
			}
		} else {
			break;
		}

		bool print_all = true;
		if (len > 0) {
			print_all = data[0];
		}

		if (lbm_heap_state.gc_num > 0) {
			heap_use = 100.0 * (float)(heap_size - lbm_heap_state.gc_last_free) / (float)heap_size;
		}

		mem_use = 100.0 * (float)(lbm_memory_num_words() - lbm_memory_num_free()) / (float)lbm_memory_num_words();

		uint8_t *send_buffer_global = mempools_get_packet_buffer();
		int32_t ind = 0;

		send_buffer_global[ind++] = packet_id;
		buffer_append_float16(send_buffer_global, cpu_use, 1e2, &ind);
		buffer_append_float16(send_buffer_global, heap_use, 1e2, &ind);
		buffer_append_float16(send_buffer_global, mem_use, 1e2, &ind);

		// Stack. Currently unused
		buffer_append_float16(send_buffer_global, 0, 1e2, &ind);

		// Result. Currently unused.
		send_buffer_global[ind++] = '\0';

		bool was_paused = lbm_get_eval_state_requested() == EVAL_CPS_STATE_PAUSED;
		if (pause_eval(0, 2000)) {
			if (!print_all) {
				stats_buffer = send_buffer_global;
				stats_ind = ind;
				lbm_symrepr_name_iterator(stats_vt_it);
				ind = stats_ind;
			}

			lbm_value *glob_env = lbm_get_global_env();
			for (int i = 0; print_all && i < GLOBAL_ENV_ROOTS; i ++) {
				if (ind > 300) {
					break;
				}

				lbm_value curr = glob_env[i];
				while (lbm_type_of(curr) == LBM_TYPE_CONS) {
					lbm_value key_val = lbm_car(curr);
					if (lbm_type_of(lbm_car(key_val)) == LBM_TYPE_SYMBOL && lbm_is_number(lbm_cdr(key_val))) {
						const char *name = lbm_get_name_by_symbol(lbm_dec_sym(lbm_car(key_val)));

						strcpy((char*)(send_buffer_global + ind), name);
						ind += strlen(name) + 1;
						buffer_append_float32_auto(send_buffer_global, lbm_dec_as_float(lbm_cdr(key_val)), &ind);
					}

					if (ind > 300) {
						break;
					}

					curr = lbm_cdr(curr);
				}
			}
		}

		if (!was_paused) {
			lbm_continue_eval();
		}

		reply_func(send_buffer_global, ind);
		mempools_free_packet_buffer(send_buffer_global);
	} break;

	case COMM_LISP_REPL_CMD: {
		if (UTILS_AGE_S(repl_time) <= 0.5) {
			return;
		}

		if (!lisp_thd_running) {
			lispif_restart(true, false);
		}

		if (lisp_thd_running) {
			lispif_lock_lbm();
			char *str = (char*)data;

			if (len <= 1) {
				commands_printf_lisp(">");
			} else if (len >= 5 && strncmp(str, ":help", 5) == 0) {
				commands_printf_lisp("== Special Commands ==");
				commands_printf_lisp(
						":help\n"
						"  Print this help text");
				commands_printf_lisp(
						":info\n"
						"  Print info about memory usage, allocated arrays and garbage collection");
				commands_printf_lisp(
						":prof start\n"
						"  Start profiler");
				commands_printf_lisp(
						":prof stop\n"
						"  Stop profiler");
				commands_printf_lisp(
						":prof report\n"
						"  Print profiler report");
				commands_printf_lisp(
						":env\n"
						"  Print current environment and variables");
				commands_printf_lisp(
						":ctxs\n"
						"  Print context (threads) info");
				commands_printf_lisp(
						":symbols\n"
						"  Print symbol names");
				commands_printf_lisp(
						":reset\n"
						"  Reset LBM");
				commands_printf_lisp(
						":pause\n"
						"  Pause LBM");
				commands_printf_lisp(
						":continue\n"
						"  Continue running LBM");
				commands_printf_lisp(
						":undef <symbol_name>\n"
						"  Undefine symbol");
				commands_printf_lisp(
						":verb\n"
						"  Toggle verbose error messages");
				commands_printf_lisp(
						":state\n"
						"  Print evaluator state");
				commands_printf_lisp(" ");
				commands_printf_lisp("Anything else will be evaluated as an expression in LBM.");
				commands_printf_lisp(" ");
			} else if (len >= 5 && strncmp(str, ":info", 5) == 0) {
				commands_printf_lisp("--(LISP HEAP)--\n");
				commands_printf_lisp("Heap size: %u Bytes\n", heap_size * 8);
				commands_printf_lisp("Used cons cells: %d\n", heap_size - lbm_heap_num_free());
				commands_printf_lisp("Free cons cells: %d\n", lbm_heap_num_free());
				commands_printf_lisp("GC counter: %d\n", lbm_heap_state.gc_num);
				commands_printf_lisp("Recovered: %d\n", lbm_heap_state.gc_recovered);
				commands_printf_lisp("Recovered arrays: %u\n", lbm_heap_state.gc_recovered_arrays);
				commands_printf_lisp("Marked: %d\n", lbm_heap_state.gc_marked);
				commands_printf_lisp("GC SP max: %u (size %u)\n", lbm_get_max_stack(&lbm_heap_state.gc_stack), lbm_heap_state.gc_stack.size);
				commands_printf_lisp("Global env cells: %u\n", lbm_get_global_env_size());
				commands_printf_lisp("--(Symbol and Array memory)--\n");
				commands_printf_lisp("Memory size: %u bytes\n", lbm_memory_num_words() * 4);
				commands_printf_lisp("Memory free: %u bytes\n", lbm_memory_num_free() * 4);
				commands_printf_lisp("Longest block free: %u bytes\n", lbm_memory_longest_free() * 4);
				commands_printf_lisp("Allocated arrays: %u\n", lbm_heap_state.num_alloc_arrays);
				commands_printf_lisp("Symbol table size: %u Bytes\n", lbm_get_symbol_table_size());
				commands_printf_lisp("Symbol table size flash: %u Bytes\n", lbm_get_symbol_table_size_flash());
				commands_printf_lisp("Symbol name size: %u Bytes\n", lbm_get_symbol_table_size_names());
				commands_printf_lisp("Symbol name size flash: %u Bytes\n", lbm_get_symbol_table_size_names_flash());
				commands_printf_lisp("Extensions: %u, max %u\n", lbm_get_num_extensions(), lbm_get_max_extensions());
				commands_printf_lisp("--(Flash)--\n");
				int32_t image_size = lbm_image_get_size() - lbm_image_get_write_index();
				commands_printf_lisp("Size       : %d\n", flash_helper_code_size_raw(CODE_IND_LISP));
				commands_printf_lisp("Imports    : %d\n", flash_helper_code_size_raw(CODE_IND_LISP) - lbm_image_get_size() * 4);
				commands_printf_lisp("Const Heap : %d\n", lbm_const_heap_state->next * 4);
				commands_printf_lisp("Image      : %d\n", image_size * 4);
				commands_printf_lisp("Free       : %d\n", (lbm_image_get_size() - lbm_const_heap_state->next - image_size) * 4);
				commands_printf_lisp("ImageVer   : %s\n", lbm_image_get_version());
				commands_printf_lisp("Map base   : 0x%08X\n", (unsigned int)(uintptr_t)flash_helper_code_data_raw(CODE_IND_LISP));
				flast_stats stats = flash_helper_stats();
				commands_printf_lisp("Erase Cnt Tot: %d\n", stats.erase_cnt_tot);
				commands_printf_lisp("Erase Cnt Max Sector: %d\n", stats.erase_cnt_max);
				commands_printf_lisp("Num sectors erased: %d\n", stats.erased_sector_num);
			} else if (strncmp(str, ":prof start", 11) == 0) {
				if (prof_running) {
					lbm_prof_init(prof_data, PROF_DATA_NUM);
					commands_printf_lisp("Profiler restarted\n");
				} else {
					lbm_prof_init(prof_data, PROF_DATA_NUM);
					prof_running = true;
					esp_timer_create(&periodic_timer_args, &prof_timer);
					// Use a period that isn't a multiple if the eval thread periods
					esp_timer_start_periodic(prof_timer, 571);
					commands_printf_lisp("Profiler started\n");
				}
			} else if (strncmp(str, ":prof stop", 10) == 0) {
				if (prof_running) {
					prof_running = false;
					esp_timer_stop(prof_timer);
				}
				commands_printf_lisp("Profiler stopped. Issue command ':prof report' for statistics\n");
			} else if (strncmp(str, ":prof report", 12) == 0) {
				lbm_uint num_sleep = lbm_prof_get_num_sleep_samples();
				lbm_uint num_system = lbm_prof_get_num_system_samples();
				lbm_uint tot_samples = lbm_prof_get_num_samples();
				lbm_uint tot_gc = 0;
				commands_printf_lisp("CID\tName\tSamples\t%%Load\t%%GC");
				for (int i = 0; i < PROF_DATA_NUM; i ++) {
					if (prof_data[i].cid == -1) break;
					tot_gc += prof_data[i].gc_count;
					commands_printf_lisp("%d\t%s\t%u\t%.3f\t%.3f",
							prof_data[i].cid,
							prof_data[i].name,
							prof_data[i].count,
							(double)(100.0 * ((float)prof_data[i].count) / (float) tot_samples),
							(double)(100.0 * ((float)prof_data[i].gc_count) / (float)prof_data[i].count));
				}
				commands_printf_lisp(" ");
				commands_printf_lisp("GC:\t%u\t%f%%\n", tot_gc, (double)(100.0 * ((float)tot_gc / (float)tot_samples)));
				commands_printf_lisp("System:\t%u\t%f%%\n", num_system, (double)(100.0 * ((float)num_system / (float)tot_samples)));
				commands_printf_lisp("Sleep:\t%u\t%f%%\n", num_sleep, (double)(100.0 * ((float)num_sleep / (float)tot_samples)));
				commands_printf_lisp("Total:\t%u samples\n", tot_samples);
			} else if (strncmp(str, ":env", 4) == 0) {
				bool was_paused = lbm_get_eval_state_requested() == EVAL_CPS_STATE_PAUSED;
				if (pause_eval(0, 1000)) {
					lbm_value *glob_env = lbm_get_global_env();
					char output[128];
					for (int i = 0; i < GLOBAL_ENV_ROOTS; i ++) {
						lbm_value curr = glob_env[i];
						while (lbm_type_of(curr) == LBM_TYPE_CONS) {
							lbm_print_value(output, sizeof(output), lbm_car(curr));
							curr = lbm_cdr(curr);

							commands_printf_lisp("  %s", output);
						}
					}
				}
				if (!was_paused) {
					lbm_continue_eval();
				}
			} else if (strncmp(str, ":ctxs", 5) == 0) {
				commands_printf_lisp("****** Running contexts ******");
				lbm_running_iterator(print_ctx_info, NULL, NULL);
				commands_printf_lisp("****** Blocked contexts ******");
				lbm_blocked_iterator(print_ctx_info, NULL, NULL);
			} else if (strncmp(str, ":symbols", 8) == 0) {
				bool was_paused = lbm_get_eval_state_requested() == EVAL_CPS_STATE_PAUSED;
				if (pause_eval(0, 1000)) {
					lbm_symrepr_name_iterator(sym_it);
					commands_printf_lisp(" ");
				}
				if (!was_paused) {
					lbm_continue_eval();
				}
			} else if (strncmp(str, ":reset", 6) == 0) {
				lispif_unlock_lbm();
				commands_printf_lisp(lispif_restart(true, flash_helper_code_size(CODE_IND_LISP) > 0) ?
						"Reset OK\n\n" : "Reset Failed\n\n");
				lispif_lock_lbm();
			} else if (strncmp(str, ":pause", 6) == 0) {
				if (pause_eval(30, 1000)) {
					commands_printf_lisp("Evaluator paused\n");
				}
			} else if (strncmp(str, ":continue", 9) == 0) {
				lbm_continue_eval();
			} else if (strncmp(str, ":undef", 6) == 0) {
				bool was_paused = lbm_get_eval_state_requested() == EVAL_CPS_STATE_PAUSED;
				if (pause_eval(30, 1000)) {
					char *sym = str + 7;
					commands_printf_lisp("undefining: %s", sym);
					commands_printf_lisp("%s", lbm_undefine(sym) ? "Cleared bindings" : "No definition found");
				}
				if (!was_paused) {
					lbm_continue_eval();
				}
			} else if (strncmp(str, ":verb", 5) == 0) {
				static bool verbose_now = false;
				verbose_now = !verbose_now;
				lbm_set_verbose(verbose_now);
				commands_printf_lisp("Verbose errors %s", verbose_now ? "Enabled" : "Disabled");
			} else if (strncmp(str, ":state", 6) == 0) {
				lbm_uint state = lbm_get_eval_state();
				switch (state) {
					case EVAL_CPS_STATE_DEAD:
						commands_printf_lisp("DEAD\n");
						break;
					case EVAL_CPS_STATE_PAUSED:
						commands_printf_lisp("PAUSED\n");
						break;
					case EVAL_CPS_STATE_NONE:
						commands_printf_lisp("NO STATE\n");
						break;
					case EVAL_CPS_STATE_RUNNING:
						commands_printf_lisp("RUNNING\n");
						break;
					case EVAL_CPS_STATE_KILL:
						commands_printf_lisp("KILLING\n");
						break;
				}
			} else {
				if (repl_buffer) {
					lispif_unlock_lbm();
					break;
				}

				if (pause_eval(30, 1000)) {
					repl_buffer = lbm_malloc_reserve(len);
					if (repl_buffer) {
						static lbm_string_channel_state_t string_tok_state;
						static lbm_char_channel_t string_tok;

						memcpy(repl_buffer, data, len);
						lbm_create_string_char_channel(&string_tok_state, &string_tok, repl_buffer);
						repl_cid = lbm_load_and_eval_expression(&string_tok);
						repl_cid_for_buffer = repl_cid;
						//lbm_image_save_constant_heap_ix();
						lbm_continue_eval();

						if (reply_func != NULL) {
							repl_time = xTaskGetTickCount();
						} else {
							repl_cid = -1;
						}
					} else {
						lbm_continue_eval();
						commands_printf_lisp("Not enough memory");
					}
				} else {
					// Cancel the pending pause when the request times out.
					lbm_continue_eval();
					commands_printf_lisp("Could not pause");
				}
			}
			lispif_unlock_lbm();
		} else {
			commands_printf_lisp("LispBM is not running");
		}
	} break;

	case COMM_LISP_STREAM_CODE: {
		static lbm_buffered_channel_state_t buffered_tok_state = {0};
		static lbm_char_channel_t buffered_string_tok = {0};

		int32_t ind = 0;
		int32_t offset = buffer_get_int32(data, &ind);
		int32_t tot_len = buffer_get_int32(data, &ind);
		int8_t restart = data[ind++];

		static int32_t offset_last = -1;
		static int16_t result_last = -1;

		if (offset == 0) {
			if (!lisp_thd_running) {
				lispif_restart(true, restart == 2 ? true : false);
			} else if (restart == 1) {
				lispif_restart(true, false);
			} else if (restart == 2) {
				lispif_restart(true, true);
			}
		}

		int32_t send_ind = 0;
		uint8_t send_buffer[50];
		send_buffer[send_ind++] = packet_id;
		buffer_append_int32(send_buffer, offset, &send_ind);

		if (offset_last == offset) {
			buffer_append_int16(send_buffer, result_last, &send_ind);
			reply_func(send_buffer, send_ind);
			break;
		}

		offset_last = offset;

		if (!lisp_thd_running) {
			result_last = -1;
			offset_last = -1;
			buffer_append_int16(send_buffer, result_last, &send_ind);
			reply_func(send_buffer, send_ind);
			break;
		}

		if (offset == 0) {
			if (string_tok_valid) {
				int timeout = 1500;
				while (!buffered_tok_state.reader_closed) {
					lbm_channel_writer_close(&buffered_string_tok);
					vTaskDelay(1 / portTICK_PERIOD_MS);
					timeout--;
					if (timeout == 0) {
						break;
					}
				}

				if (timeout == 0) {
					result_last = -2;
					offset_last = -1;
					buffer_append_int16(send_buffer, result_last, &send_ind);
					commands_printf_lisp("Reader not closing");
					reply_func(send_buffer, send_ind);
					break;
				}
			}

			lispif_lock_lbm();

			if (!pause_eval(30, 1000)) {
				lbm_continue_eval();
				lispif_unlock_lbm();
				result_last = -3;
				offset_last = -1;
				buffer_append_int16(send_buffer, result_last, &send_ind);
				commands_printf_lisp("Could not pause");
				reply_func(send_buffer, send_ind);
				break;
			}

			lbm_create_buffered_char_channel(&buffered_tok_state, &buffered_string_tok);
			string_tok_valid = true;

			if (lbm_load_and_eval_program(&buffered_string_tok, "main-s") <= 0) {
				lbm_continue_eval();
				lispif_unlock_lbm();
				result_last = -4;
				offset_last = -1;
				buffer_append_int16(send_buffer, result_last, &send_ind);
				commands_printf_lisp("Could not start eval");
				reply_func(send_buffer, send_ind);
				break;
			}

			lbm_continue_eval();
			lispif_unlock_lbm();
		}

		if (!string_tok_valid) {
			result_last = -15;
			buffer_append_int16(send_buffer, result_last, &send_ind);
			commands_printf_lisp("Tokenizer Invalid");
			reply_func(send_buffer, send_ind);
			break;
		}

		int32_t written = 0;
		int timeout = 1500;
		while (ind < (int32_t)len) {
			int ch_res = lbm_channel_write(&buffered_string_tok, (char)data[ind]);

			if (ch_res == CHANNEL_SUCCESS) {
				ind++;
				written++;
				timeout = 1500;
			} else if (ch_res == CHANNEL_READER_CLOSED) {
				break;
			} else {
				vTaskDelay(1 / portTICK_PERIOD_MS);
				timeout--;
				if (timeout == 0) {
					break;
				}
			}
		}

		if (ind == (int32_t)len) {
			if ((offset + written) == tot_len) {
				lbm_channel_writer_close(&buffered_string_tok);
				//lbm_image_save_constant_heap_ix();
				string_tok_valid = false;
				offset_last = -1;
				commands_printf_lisp("Stream done, starting...");
			}

			result_last = 0;
			buffer_append_int16(send_buffer, result_last, &send_ind);
		} else {
			if (timeout == 0) {
				result_last = -5;
				offset_last = -1;
				buffer_append_int16(send_buffer, result_last, &send_ind);
				commands_printf_lisp("Stream timed out");
			} else {
				result_last = -6;
				offset_last = -1;
				buffer_append_int16(send_buffer, result_last, &send_ind);
				commands_printf_lisp("Stream closed");
			}
		}

		reply_func(send_buffer, send_ind);
	} break;

	case COMM_LISP_RMSG: {
		lispif_process_rmsg(data[0], data + 1, len - 1);
	} break;

	default:
		break;
	}
}

static void done_callback(eval_context_t *ctx) {
	lispif_clear_app_data_reply(ctx->id);
	lbm_cid cid = ctx->id;
	lbm_value t = ctx->r;

	if (cid == repl_cid) {
		if (UTILS_AGE_S(repl_time) < 0.5) {
			char output[128];
			lbm_print_value(output, sizeof(output), t);
			commands_printf_lisp("> %s", output);
		} else {
			repl_cid = -1;
		}
	}

	if (cid == repl_cid_for_buffer && repl_buffer) {
		lbm_free(repl_buffer);
		repl_buffer = 0;
	}

	if (cid == main_cid) {
		//lbm_image_save_constant_heap_ix();
		main_cid = -1;
	}
}

// A panicking task watchdog turns a hang, e.g. an interrupt storm, into a
// reboot, but would also reboot during long computations. It is therefore only
// armed by scripts that ask for it, and disarmed again whenever LBM stops so that
// a code upload or image boot can't trigger it.
void lispif_task_wdt_set(bool panic, uint32_t timeout_ms) {
	esp_task_wdt_config_t cfg = {
		.timeout_ms = timeout_ms,
		.trigger_panic = panic,
	};
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0
	cfg.idle_core_mask |= 1 << 0;
#endif
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1
	cfg.idle_core_mask |= 1 << 1;
#endif
	esp_task_wdt_reconfigure(&cfg);
}

void lispif_stop(void) {
	lispif_task_wdt_set(false, CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000);

	if (!lisp_thd_running) {
		return;
	}

	lispif_stop_lib();

	lispif_lock_lbm();

	lbm_kill_eval();
	int timeout = 2000;
	while (lisp_thd_running) {
		lbm_kill_eval();
		vTaskDelay(1 / portTICK_PERIOD_MS);
		timeout--;
		if (timeout == 0) {
			break;
		}
	}

	if (lisp_thd_running) {
		vTaskDelete(eval_task);
		lisp_thd_running = false;
		commands_printf_lisp("Killed eval task as it didn't stop when asked to");
	}
	if (repl_buffer) {
		lbm_free(repl_buffer);
		repl_buffer = 0;
	}
	repl_cid = -1;
	repl_cid_for_buffer = -1;

	lispif_unlock_lbm();
}

bool lispif_restart(bool print, bool load_code) {
	bool res = false;

	restart_cnt++;
	string_tok_valid = false;

	if (prof_running) {
		prof_running = false;
		esp_timer_stop(prof_timer);
	}

	char *code_data = (char*)flash_helper_code_data_ptr(CODE_IND_LISP);
	int32_t code_len = flash_helper_code_size(CODE_IND_LISP);

	if (!load_code || (code_data != 0 && code_len > 0)) {
		lispif_disable_all_events();

		bool save_heap = lisp_thd_running && lbm_image_exists();

		lispif_stop();

		if (save_heap) {
			//lbm_image_save_constant_heap_ix();
		}

		int code_chars = 0;
		if (code_data) {
			code_chars = strnlen(code_data, code_len);
		} else {
			code_data = (char*)flash_helper_code_data_raw(CODE_IND_LISP);
		}

		if (!code_data) {
			return false;
		}

		bool new_image_created = false;
		image_max_ind = 0;
		image_ptr = (lbm_uint*)(code_data + code_len + 32);
		image_ptr = (lbm_uint*)((uint32_t)image_ptr & 0xFFFFFFF0);
		if ((((uint32_t)code_data + flash_helper_code_size_raw(CODE_IND_LISP))) > (uint32_t)image_ptr) {
			uint32_t image_len = ((uint32_t)code_data + flash_helper_code_size_raw(CODE_IND_LISP)) - (uint32_t)image_ptr;
			image_len /= sizeof(lbm_uint);
			image_len &= 0xFFFFFFF0;

			bool lbm_ok = lbm_init(heap, heap_size, memory_array, mem_size, bitmap_array,
					bitmap_size,
					GC_STACK_SIZE,
					PRINT_STACK_SIZE, extension_storage,
					sizeof(extension_storage) / sizeof(extension_storage[0]));

			if (!lbm_ok) {
				commands_printf_lisp("lbm_init failed (heap=%p mem=%p bmp=%p free=%u)",
						heap, memory_array, bitmap_array,
						(unsigned)esp_get_free_heap_size());
				return false;
			}

			lbm_set_usleep_callback(sleep_callback);
			lbm_set_printf_callback(commands_printf_lisp);
			lbm_set_ctx_done_callback(done_callback);

			lbm_image_init((uint32_t*)image_ptr, image_len, image_write);

			const esp_partition_t *running = esp_ota_get_running_partition();
			esp_app_desc_t running_app_info;
			esp_ota_get_partition_description(running, &running_app_info);
			char ver_str[32];
			snprintf(ver_str, sizeof(ver_str), "%02X%02X%02X%02X%02X%02X%02X%02X-%08X",
				running_app_info.app_elf_sha256[0], running_app_info.app_elf_sha256[1], running_app_info.app_elf_sha256[2], running_app_info.app_elf_sha256[3],
				running_app_info.app_elf_sha256[4], running_app_info.app_elf_sha256[5], running_app_info.app_elf_sha256[6], running_app_info.app_elf_sha256[7],
				(unsigned int)(uintptr_t)flash_helper_code_data_raw(CODE_IND_LISP));

			if (!lbm_image_exists() || strcmp(lbm_image_get_version(), ver_str) != 0) {
				commands_printf_lisp("Preparing new image...");
				for (uint32_t i = 0; i < image_len;i++) {
					image_write(0xffffffff, i, true);
				}
				image_max_ind = 0;
				lbm_image_create(ver_str);
				new_image_created = true;
			}

			lbm_image_boot();
			lbm_add_eval_symbols();
			lbm_eval_init_events(30);

			xTaskCreatePinnedToCore(eval_thread, "lbm_eval", 3584, NULL, 6, NULL, tskNO_AFFINITY);
			lisp_thd_running = true;

			lbm_pause_eval();
			while (lbm_get_eval_state() != EVAL_CPS_STATE_PAUSED) {
				vTaskDelay(1 / portTICK_PERIOD_MS);
			}

		} else {
			commands_printf_lisp("Not enough space to create image");
			return false;
		}

		bool main_found = false;
		lbm_uint main_sym = ENC_SYM_NIL;
		if (lbm_get_symbol_by_name("main", &main_sym)) {
			lbm_value binding;
			if (lbm_global_env_lookup(&binding, lbm_enc_sym(main_sym))) {
				if ((lbm_is_cons(binding) && lbm_car(binding) == ENC_SYM_CLOSURE) || lbm_is_bytecode(binding)) {
					code_data = "(main)";
					main_found = true;
				}
			}
		}
		
		lispif_load_vesc_extensions(main_found);
#ifdef HW_USE_NAV
		lispif_nav_load_extensions();
#endif

		for (int i = 0;i < EXT_LOAD_CALLBACK_LEN;i++) {
			if (ext_load_callbacks[i] == 0) {
				break;
			}

			ext_load_callbacks[i](main_found);
		}

		// Bundled imports are now bound lazily by ext_import (import extension)
		// each time an (import "path" 'sym) line actually evaluates, instead
		// of once here up front.

		if (load_code) {
			static lbm_string_channel_state_t string_tok_state;
			static lbm_char_channel_t string_tok;

			if (print) {
				if (main_found) {
					commands_printf_lisp("Running main-function");
				} else {
					commands_printf_lisp("Parsing %d characters", code_chars);
				}
			}

			lbm_create_string_char_channel(&string_tok_state, &string_tok, code_data);
			main_cid = lbm_load_and_eval_program_incremental(&string_tok, "main-u");

			// The first time a new image is created we save the const heap ptr after main exits. This makes
			// it more likely to work with code using const blocks from before there were images. We do
			// not want to store the const heap pointer each reboot as that will consume more flash with
			// each boot.
			if (!new_image_created) {
				main_cid = -1;
			}
		}

		lbm_continue_eval();

		res = true;
	}

	return res;
}

void lispif_add_ext_load_callback(void (*p_func)(bool)) {
	for (int i = 0;i < EXT_LOAD_CALLBACK_LEN;i++) {
		if (ext_load_callbacks[i] == 0 || ext_load_callbacks[i] == p_func) {
			ext_load_callbacks[i] = p_func;
			break;
		}
	}
}

bool lispif_is_eval_task(void) {
	return eval_task == xTaskGetCurrentTaskHandle();
}

static void sleep_callback(uint32_t us) {
	TickType_t t = us / (portTICK_PERIOD_MS * 1000);
	if (t == 0) {
		t = 1;
	}
	vTaskDelay(t);
}

static bool image_write(uint32_t w, int32_t ix, bool const_heap) {
	if (const_heap && ix > image_max_ind) {
		image_max_ind = ix;
	}

	if (image_ptr[ix] == w) {
		return true;
	}

	uint32_t offset = (uint32_t)image_ptr - (uint32_t)flash_helper_code_data_raw(CODE_IND_LISP) + sizeof(lbm_uint) * ix;
	flash_helper_write_code(CODE_IND_LISP, offset, (uint8_t*)&w, sizeof(lbm_uint), (image_max_ind - ix) * sizeof(lbm_uint));

	if (image_ptr[ix] != w) {
		return false;
	}

	return true;
}

static void eval_thread(void *arg) {
	(void)arg;
	eval_task = xTaskGetCurrentTaskHandle();
	lbm_run_eval();
	lisp_thd_running = false;
	vTaskDelete(NULL);
}
