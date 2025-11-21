/*
 * Combined BLE Central/Peripheral with NUS, Custom UART, Flash, RTC and LED Control
 */


 #include <zephyr/kernel.h>
 #include <zephyr/device.h>
 #include <zephyr/devicetree.h>
 #include <zephyr/bluetooth/bluetooth.h>
 #include <zephyr/bluetooth/hci.h>
 #include <zephyr/bluetooth/conn.h>
 #include <zephyr/bluetooth/uuid.h>
 #include <zephyr/bluetooth/gatt.h>
 #include <zephyr/drivers/uart.h>
 #include <zephyr/drivers/gpio.h>
 #include <zephyr/drivers/flash.h>
 #include <zephyr/drivers/rtc.h>
 #include <zephyr/settings/settings.h>
 #include <bluetooth/services/nus.h>
 #include <bluetooth/services/nus_client.h>
 #include <bluetooth/gatt_dm.h>
 #include <bluetooth/scan.h>
 #include <errno.h>
 #include <string.h>
 #include <stdlib.h>
 #include <time.h>
 #include <zephyr/logging/log.h>
 #include <zephyr/sys/ring_buffer.h>
 #include <zephyr/sys/byteorder.h>
 #include <stdio.h>
 #include <zephyr/drivers/watchdog.h>
 #include <zephyr/sys/reboot.h>
 #include <zephyr/kernel.h>
 #include <zephyr/drivers/gpio.h>
 #include <bluetooth/gatt_dm.h>
 #include <zephyr/kernel.h>
 #include <zephyr/drivers/gpio.h>
 #include <zephyr/drivers/spi.h>
 #include <zephyr/logging/log.h>
 #include <zephyr/bluetooth/bluetooth.h>
 #include <zephyr/bluetooth/hci.h>
 #include <zephyr/bluetooth/uuid.h>
 #include <zephyr/sys/heap_listener.h>
 #include <zephyr/sys/mem_blocks.h>
#include <zephyr/logging/log.h>

static size_t total_allocated = 0;
static size_t total_freed = 0;

 //#define SYSTEM_RESET_INTERVAL_MS (5U * 60U * 1000U) /* 5 minutes */
#define SYSTEM_RESET_INTERVAL_MS (24U * 60U * 60U * 1000U) /* 24 h */
#define SYSTEM_RESET_CHECK_INTERVAL_MS 60000 /* check every minute */

static int64_t boot_time_ms;
static int64_t last_check_ms;

 #define MAX_CONNECTION_ATTEMPTS 3
static int connection_attempts = 0;
static bt_addr_le_t last_connected_addr;
 
 #define DEVICE_NAME_MAX_LEN 32
 
 LOG_MODULE_REGISTER(combined_ble, LOG_LEVEL_INF);
 
 /* Hardware Configuration */
 #define LED_PIN 17
 #define BLINK_INTERVAL_MS 5000
 #define GPIO0_NODE DT_NODELABEL(gpio0)
 #define UART_DEVICE_NODE DT_NODELABEL(uart0)
 #define WDT_FEED_INTERVAL_MS 2000
#define WDT_TIMEOUT_MS 3*60000    //7*60000

static bool system_busy = false;  // Master busy flag
static bool uart_operation_active = false;
static bool flash_operation_active = false;

static struct k_mutex operation_mutex;

static int64_t last_reset_check_time = 0;
static bool system_reset_scheduled = false;

static const struct device *wdt_dev;
static int wdt_channel_id;

static bool epoch_reception_in_progress = false;
static uint8_t epoch_buffer[4];  // 32-bit epoch time

// Add this function prototype at the top (before handle_uart_epoch_reception)
static int set_rtc_from_epoch(uint32_t epoch_time);

///////////////////////////////////////////////////////////////////////////
/* Multilink Configuration */
#define MAX_CONNECTIONS 3
#define CONNECTION_TIMEOUT_MS 30000       // FOR BLE CONNECTION TIME OUT 

/* Connection states */
typedef enum {
    CONN_STATE_FREE = 0,
    CONN_STATE_CONNECTED,
    CONN_STATE_SUBSCRIBED,
    CONN_STATE_DATA_READY
} conn_state_t;


/* Custom UART Client Structure */
struct bt_custom_client {
    struct bt_conn *conn;
    uint16_t value_handle;
    uint16_t cccd_handle;
};

/* ===== ENHANCED CONNECTION REFERENCE TRACKING ===== */
#define TRACK_CONN_REFS 1

#if TRACK_CONN_REFS
static int global_ref_count = 0;
static struct bt_conn *last_ref_conn = NULL;
static struct bt_conn *last_unref_conn = NULL;
// Add these global flags
static bool flash_write_in_progress = false;
static int pending_flash_slot = -1;

//static struct bt_custom_client my_custom_clients[MAX_CONNECTIONS];


///////////////////////////////////////////////////////////////////////////


#define UART_RETRY_ATTEMPTS 3          // 3 retry attempts as requested
#define UART_RETRY_INTERVAL_MS 60000    // 1 second between retries (adjust as needed)
#define FLASH_MAX_CYCLE_COUNT 1000     // Your maximum flash cycle count
 
/* Flash Configuration */
#define FLASH_BASE_ADDR        0x00065000
#define FLASH_ERASE_SIZE       0x1A000
#define FLASH_END_ADDR         0x0007E000
#define FLASH_PARAM_ADDR       0x0007F000  // For storing pointers
#define FLASH_PAGE_SIZE        4096
#define LOG_SIZE               1040
#define LOGS_PER_WRITE         10        // Number of logs to buffer before flash write
#define TOTAL_LOG_SIZE         (LOG_SIZE * LOGS_PER_WRITE)
#define FLASH_MAX_CYCLES       1    //1       // Number of write cycles before sending via UART
#define CMP_VALID_DATA_BYTE 0xC1
#define RTC_TICK_CNT_CHECK 60
#define UPADTE_PERIODIC_FLASH_PARAMS_CNT 20
#define UART_SEND_DATALOGS 10
#define SCAN_RESUME_CHK_1 0xD1
#define SCAN_RESUME_CHK_2 0x01


/*
#define SPI_NODE DT_NODELABEL(spi3)
#define CS_GPIO_PORT DT_NODELABEL(gpio0)
#define CS_PIN 4  // Change to your actual CS pin number

static const struct device *spi_dev = DEVICE_DT_GET(SPI_NODE);
static const struct device *cs_gpio_dev = DEVICE_DT_GET(CS_GPIO_PORT);
*/
 
 /* BLE Configuration */
 #define UART_BUF_SIZE 20
 #define NUS_WRITE_TIMEOUT K_MSEC(150)
 #define UART_WAIT_FOR_BUF_DELAY K_MSEC(50)
 #define UART_RX_TIMEOUT 5000000
 
 /* Data Transmission */
 #define TOTAL_FRAMES 26
 #define FRAME_SIZE 40
 #define TOTAL_DATA_SIZE 10400
 #define CHUNK_SIZE 1040
 #define NUM_CHUNKS (TOTAL_DATA_SIZE / CHUNK_SIZE)
 #define SEND_INTERVAL_MS (5 * 60 * 1000)  // 5 minutes
 
 #define FLASH_OPERATION_TIMEOUT_MS 1000
 
 #define BT_UUID_CUSTOM_UART_VAL \
	 BT_UUID_128_ENCODE(0x5d501457, 0x1baf, 0x4b06, 0xbf37, 0x58ae4fe51e0f)
 
 #define ZEPHYR_USER_NODE DT_PATH(zephyr_user)
 /* Work item to process logs after all frames are received */
 static void process_log_handler(struct k_work *work);
 K_WORK_DEFINE(process_log_work, process_log_handler);

 /* UART Frame Definitions */
// UART Frame Definitions (updated with your correct values)
#define UART_START_FRAME_1 0xB1             /**< UART start frame byte 1 */
#define UART_START_FRAME_2 0x01              /**< UART start frame byte 2 */
#define EPOCH_ACK 0xA1                       /**< UART data epoch receive success (ACK) */
#define UART_DATASEND_ACK_BYTE_1 0xB1        /**< UART data receive success (ACK BYTE 1) */
#define UART_DATASEND_ACK_BYTE_2 0x01        /**< UART data receive success (ACK BYTE 2) */
#define UART_DATASEND_ACK_BYTE_3 0x00        /**< UART data receive success (ACK BYTE 3) */
#define UART_DATASEND_ACK 0x00               /**< UART data receive success (ACK BYTE 4) */
#define UART_DATASEND_NACK 0x55              /**< UART data receive SUCCESS (NACK BYTE 4) */
#define UART_RETRY_FOR_LAST_LOGS 5
 #define MAX_LOGS 3
 //static uint8_t log_buffer[MAX_LOGS][TOTAL_FRAMES * FRAME_SIZE];
#define COMP_EPOCH_DIFF_WITH_STM 1800 
  
bool uart_busy_flag = false;
bool uart_datalogs_send_ack_flag = false;
//bool data_non_empty_check = false;
bool check_uart_txdata_flag = false;
bool set_uart_garbage_response_flag = false;
bool uart_single_log_ack_flag = false;
bool set_periodic_flash_params_update_flag = false;
bool scan_start_flag_check = false;

uint8_t rtc_tick_cycle_per_minute = 0;
uint8_t uart_retry_cnt_for_last_logs = 0;
uint32_t received_epoch = 0;
uint32_t update_epoch_manually = 0;

 uint8_t globalupper[1040]={0};
 int globalupper_index=0;
 uint8_t uart_repsonse_data_varify[10] = {0};
 uint8_t uart_singlelog_ack_chk[5] = {0};
static struct uart_data_t rx_a;   /* single RX buffer */

 uint8_t count= 0;
 uint8_t count_discon=0;
 static uint8_t count_t = 0;


struct bt_hci_vs_static_addr *addrs;
static char addr_str[BT_ADDR_STR_LEN];
int addr_count;
 
 static const struct gpio_dt_spec xtal_1 = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, xtal_1_gpios);
 static const struct gpio_dt_spec xtal_2 = GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, xtal_2_gpios);
 /*
 #define TX_EN_NODE   DT_NODELABEL(nrf21540_tx_en)
 #define RX_EN_NODE   DT_NODELABEL(nrf21540_rx_en)
 #define PDN_NODE     DT_NODELABEL(nrf21540_pdn)
 #define ANT_SEL_NODE DT_NODELABEL(nrf21540_ant_sel)
 #define MODE_NODE    DT_NODELABEL(nrf21540_mode)
 
 static const struct gpio_dt_spec tx_en_gpio   = GPIO_DT_SPEC_GET(TX_EN_NODE, gpios);
 static const struct gpio_dt_spec rx_en_gpio   = GPIO_DT_SPEC_GET(RX_EN_NODE, gpios);
 static const struct gpio_dt_spec pdn_gpio     = GPIO_DT_SPEC_GET(PDN_NODE, gpios);
 static const struct gpio_dt_spec ant_sel_gpio = GPIO_DT_SPEC_GET(ANT_SEL_NODE, gpios);
 static const struct gpio_dt_spec mode_gpio    = GPIO_DT_SPEC_GET(MODE_NODE, gpios);
*/

///////////////////////////////////////////////////////////////////////////
 /* Connection Management */
//static struct bt_conn *conn_pool[MAX_CONNECTIONS] = {NULL};
static conn_state_t conn_states[MAX_CONNECTIONS] = {CONN_STATE_FREE};
static bt_addr_le_t conn_addresses[MAX_CONNECTIONS];
//static uint8_t conn_index_map[MAX_CONNECTIONS] = {0xFF}; // Maps connection to index

/* Per-connection data buffers */
static uint8_t full_data[MAX_CONNECTIONS][TOTAL_FRAMES * FRAME_SIZE];
static size_t received_frames[MAX_CONNECTIONS] = {0};
static uint8_t current_log_index_ram[MAX_CONNECTIONS] = {0};
static uint8_t log_buffer[MAX_CONNECTIONS][LOGS_PER_WRITE][LOG_SIZE];

/* Per-connection BLE handles */
static uint16_t my_char_handle[MAX_CONNECTIONS] = {0};
static uint16_t my_cccd_handle[MAX_CONNECTIONS] = {0};
static struct bt_custom_client my_custom_clients[MAX_CONNECTIONS];

/* Per-connection flags */
static bool ble_data_ready_flag[MAX_CONNECTIONS] = {false};
static bool data_non_empty_check[MAX_CONNECTIONS] = {false};
static int work_conn_map[MAX_CONNECTIONS];
static struct bt_conn *conn_connecting;  // Stack-owned, no ref
static struct bt_conn *conn_pool[MAX_CONNECTIONS];  // App-owned, with ref

static bt_addr_le_t connection_blacklist[10];
static int blacklist_count = 0;
static bool all_frames_received[MAX_CONNECTIONS] = {false};  // Add this globally or statically at top

/* Mutex for shared resources */
static struct k_mutex conn_mutex;
static struct k_mutex flash_mutex;
static struct k_mutex uart_mutex;

///////////////////////////////////////////////////////////////////////////

 /* Custom UART Service UUID */
 static struct bt_uuid_128 custom_uart_uuid = BT_UUID_INIT_128(
	 0x0F, 0x1E, 0xE5, 0x4F, 0xAE, 0x58, 0x37, 0xBF,
	 0x06, 0x4B, 0xAF, 0x1B, 0x57, 0x14, 0x50, 0x5D
 );
 
 /* Global Variables */
 static const struct device *led_dev;
 static const struct device *uart_dev = DEVICE_DT_GET(UART_DEVICE_NODE);
 static const struct device *flash_dev;
 static const struct device *rtc_dev = DEVICE_DT_GET_ANY(zephyr_rtc_emul);
 
 static struct bt_conn *default_conn;
 static struct bt_nus_client nus_client;
 static struct k_timer blink_timer;
 static struct k_work_delayable uart_work;
 static K_FIFO_DEFINE(fifo_uart_rx_data);
 static K_FIFO_DEFINE(fifo_uart_tx_data);
 

// Add these declarations
static void process_complete_data_for_connection(int conn_index, const uint8_t *data, size_t len);
static int flash_write_buffered_logs_for_connection(int conn_index);
static int find_free_connection_slot(void);
static int find_connection_index(struct bt_conn *conn);
static void cleanup_connection(int conn_index);
static int force_flash_write_partial_logs(int conn_index);
 
/* Global Variables */
//static uint8_t log_buffer[LOGS_PER_WRITE][LOG_SIZE];
static struct flash_params flash_state;
static const struct device *flash_dev;
static bool uart_tx_flag = false;
static bool uart_start_frame_send = false;
static bool scan_paused = false;
static bool epoch_send_in_progress = false;
static int uart_retry_count = 0;
static struct k_work_delayable uart_retry_work;
//bool ble_data_ready_flag = false;
bool ble_comm_check_flag = false;
//bool scan_started_by_stm = false;
//bool initial_scan_started = false;


////////////////////////////////////////////////////////////////////
/* Per-connection BLE parameters */
static struct bt_gatt_exchange_params exchange_params[MAX_CONNECTIONS];
static struct bt_gatt_subscribe_params subscribe_params[MAX_CONNECTIONS];
static struct bt_gatt_discover_params discover_params[MAX_CONNECTIONS];
static struct bt_gatt_write_params write_params[MAX_CONNECTIONS];

// Define work items for delayed operations
// Add these function declarations at the top (after includes)
static void scan_resume_handler(struct k_work *work);
static void blacklist_cleanup_handler(struct k_work *work);
static void delayed_mtu_exchange_handler(struct k_work *work);
static bool is_blacklisted(const bt_addr_le_t *addr);
static void add_to_blacklist(const bt_addr_le_t *addr);
//static void process_complete_data(uint8_t *data, size_t len);

// Fix work item definitions
static K_WORK_DELAYABLE_DEFINE(scan_resume_work, scan_resume_handler);
static K_WORK_DELAYABLE_DEFINE(blacklist_cleanup_work, blacklist_cleanup_handler);


////////////////////////////////////////////////////////////////////


 /* Custom UART Client */
 //static struct bt_gatt_discover_params discover_params;
 //static uint16_t my_char_handle = 0;
// static uint16_t my_cccd_handle = 0;
 
 /*struct bt_custom_client {
	 struct bt_conn *conn;
	 uint16_t value_handle;
	 uint16_t cccd_handle;
 };
 static struct bt_custom_client my_custom_client;*/
// Global variables for flash parameters (like main.c)

uint32_t read_flash_buff[6] = {0};
uint32_t flash_wr_params[6] = {0};
int err = 0;
uint32_t required_space = TOTAL_LOG_SIZE;
uint8_t flash_write_varification_success = 0;
uint8_t flash_wr_success_count = 0;
uint32_t rtc_tick_cnt = 0;

// Modify your flash_params structure
struct flash_params {
    uint32_t flash_logstorage_next_addr;
    uint32_t flashlog_read_addr;
    uint32_t  flash_datalog_write_count;
    uint32_t rtc_calender_epoch;
    uint32_t print_scan_device_count;
    uint32_t printf_uart_send_datalaog_cnt;
};

// Add this global variable for RAM-only index
//static uint8_t current_log_index_ram = 0;
 
// UART Response Types
typedef enum {
    UART_RESPONSE_NONE,
    UART_RESPONSE_DATA_ACK,
    UART_RESPONSE_DATA_NACK,
    UART_RESPONSE_EPOCH_ACK,
    UART_RESPONSE_GARBAGE
} uart_response_type_t;

// Global variables for UART handling
static uint8_t uart_response_data[10] = {0};
static uint8_t uart_expected_length = 0;
static uart_response_type_t uart_response_type = UART_RESPONSE_NONE;
static bool uart_response_received = false;

 /* Data Buffers */
 //static uint8_t full_data[TOTAL_FRAMES * FRAME_SIZE];
 static uint8_t ble_temp_data_buffer[TOTAL_DATA_SIZE] = {0};
 int ble_temp_data_buffer_idx = 0;
 uint8_t datalog_cnt_for_device = 0;
 //static size_t received_frames = 0;
 static uint8_t uart_data[TOTAL_DATA_SIZE];
 static int current_chunk = 0;
 uint32_t previous_packet_counter = 0;
 uint8_t current_device_name[10] = {0};
 uint8_t previous_device_name[10] = {0};
 uint8_t epoch_wr_counter_check = 0;

 /* Forward declarations */
static void start_scan(void);
static void stop_scan(void);
int pause_scan(void);
int resume_scan(void);
 static void on_connected(struct bt_conn *conn, uint8_t err);
 static void on_disconnected(struct bt_conn *conn, uint8_t reason);
 static void on_security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err);
 static void discovery_complete(struct bt_gatt_dm *dm, void *context);
 static void discovery_service_not_found(struct bt_conn *conn, void *context);
 static void discovery_error(struct bt_conn *conn, int err, void *context);
 static void auth_cancel(struct bt_conn *conn);
 static void pairing_complete(struct bt_conn *conn, bool bonded);
 static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason);
 static void print_current_time_t(struct bt_conn *conn);
 static int flash_params_store(void);
static int uart_send_stored_logs(void);
static void handle_uart_start_frame_send(void);
static int uart_wait_for_ack(void);

void chk_data_epoch_ack_flag_set();
void send_uart_data_completion_ack();
void set_rtc_cal_from_stm32_epoch();
void check_uart_retry_tmr_to_start();
void check_datalog_in_flash_before_overwrite();
void print_ble_mac_address(void);
//************************************************************************ */
// hardfault handler


static struct bt_conn *dbg_bt_conn_ref(struct bt_conn *conn, const char *file, int line) {
    if (conn) {
        LOG_DBG("REF++ %p (total refs: %d) at %s:%d", 
                conn, global_ref_count + 1, file, line);
        last_ref_conn = conn;
    } else {
        LOG_ERR(" Attempted to ref NULL connection at %s:%d", file, line);
    }
    
    struct bt_conn *result = bt_conn_ref(conn);
    if (result) {
        global_ref_count++;
        LOG_DBG(" GLOBAL REF COUNT: %d", global_ref_count);
    }
    return result;
}

static void dbg_bt_conn_unref(struct bt_conn *conn, const char *file, int line) {
    if (conn) {
        LOG_DBG("REF-- %p (total refs: %d) at %s:%d", 
                conn, global_ref_count - 1, file, line);
        last_unref_conn = conn;
    } else {
        LOG_ERR(" Attempted to unref NULL connection at %s:%d", file, line);
    }
    
    int before = global_ref_count;
    bt_conn_unref(conn);
    if (conn) {
        global_ref_count--;
        LOG_DBG(" GLOBAL REF COUNT: %d", global_ref_count);
    }
    
    if (global_ref_count < 0) {
        LOG_ERR(" CRITICAL: Global ref count negative! Was %d, now %d", 
                before, global_ref_count);
    }
}

// Override standard functions
#define bt_conn_ref(c)    dbg_bt_conn_ref(c, __FILE__, __LINE__)
#define bt_conn_unref(c)  dbg_bt_conn_unref(c, __FILE__, __LINE__)

// Function to print current ref status
static void print_ref_status(void) {
    static int64_t last_status_time = 0;
    int64_t now = k_uptime_get();
    
    if (now - last_status_time < 10000) { // Every 10 seconds
        return;
    }
    last_status_time = now;
    LOG_INF("\n");
    LOG_INF("============ REFERENCE STATUS: Global count = %d, Last ref: %p, Last unref: %p",
           global_ref_count, last_ref_conn, last_unref_conn);
}
#else
static void print_ref_status(void) {
    // No-op when disabled
}
#endif
/* ===== END ENHANCED REFERENCE TRACKING ===== */



// Change this structure definition
struct delayed_work_container {
    struct k_work_delayable work;
    int conn_index;
};
static struct delayed_work_container mtu_exchange_work[MAX_CONNECTIONS];

static void scan_resume_handler(struct k_work *work)
{
    int err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
    if (err) {
        LOG_ERR("Failed to resume scanning (err %d)", err);
        k_work_reschedule(&scan_resume_work, K_SECONDS(5));
    } else {
        LOG_INF("Scanning resumed successfully");
    }
}


static void debug_buffer_status(void)
{
    static int64_t last_debug_time = 0;
    int64_t now = k_uptime_get();
    
    // Only print every 30 seconds
    if (now - last_debug_time < 30000) {
        return;
    }
    last_debug_time = now;

    LOG_INF("=== BUFFER STATUS DEBUG ===");
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        LOG_INF("Slot %d: state=%d, buffered=%d/%d, data_ready=%d", 
               i, conn_states[i], current_log_index_ram[i], LOGS_PER_WRITE, 
               ble_data_ready_flag[i]);
    }
    LOG_INF("============================");
}


void k_sys_fatal_error_handler(unsigned int reason, const z_arch_esf_t *esf)
{
    unsigned int key = irq_lock(); // Disable interrupts

    flash_params_store(); // Your function to save data to flash

    irq_unlock(key); // Re-enable interrupts (optional, as reset will re-enable anyway)

    sys_reboot(SYS_REBOOT_COLD); // Reset the system
}

//******************************************************************************** */

//********************************* k timer ********************************************** 
/* Timer objects */
static struct k_timer uart_retry_timer;
static struct k_timer reset_timer;
static struct k_timer uart_res_timeout_timer;




#define ONE_DAY_TIMER_CNT 1440
#define RESET_DAY_COUNT 7
#define RESET_DEVICE_CNT (ONE_DAY_TIMER_CNT * RESET_DAY_COUNT)

bool uart_retry_timer_started = false;
bool device_reset_flag = false;
bool uart_response_timeout_flag = false;
bool uart_res_tmr_started_flag = false;
int reset_timer_count_chk = 0;

// Expiry/stop handlers 
static void uart_retry_timer_timeout(struct k_timer *timer_id);
static void uart_retry_timer_stopped(struct k_timer *timer_id);
static void reset_timer_timeout(struct k_timer *timer_id);
static void reset_timer_stopped(struct k_timer *timer_id);
static void uart_resp_timeout_handle(struct k_timer *timer_id); 
static void uart_resp_timeout_stop(struct k_timer *timer_id);


static int64_t connection_start_time[MAX_CONNECTIONS] = {0};

static void check_connection_timeouts(void)
{
    static int64_t last_timeout_check = 0;
    int64_t now = k_uptime_get();
    
    if (now - last_timeout_check < 5000) { // Check every 5 seconds
        return;
    }
    last_timeout_check = now;

    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_states[i] == CONN_STATE_CONNECTED && conn_pool[i]) {
            // If connected but not subscribed within timeout, disconnect
            if ((now - connection_start_time[i]) > CONNECTION_TIMEOUT_MS) {
                LOG_WRN("Connection timeout for slot %d - disconnecting", i);
               // bt_conn_disconnect(conn_pool[i], BT_HCI_ERR_REMOTE_USER_TERM_CONN);
                cleanup_connection(i);
            }
        }
    }
}

static void print_memory_stats(void) {
    static int64_t last_mem_check = 0;
    int64_t now = k_uptime_get();
    
    // Rate limiting - good as is
    if (now - last_mem_check < 30000) {
        return;
    }
    last_mem_check = now;
    LOG_INF("\n");
    LOG_INF("==========================================================================================");
    
    LOG_INF("=== COMPREHENSIVE SYSTEM STATUS ===");
    
    // THREAD-SAFE: Protect shared data with mutex
    k_mutex_lock(&conn_mutex, K_FOREVER);
    
    int active_conns = 0;
    int subscribed_conns = 0;
    int free_slots = 0;
    int total_buffered_logs = 0;
    int data_ready_conns = 0;
    
    // Enhanced connection analysis
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_states[i] != CONN_STATE_FREE) {
            active_conns++;
            
            if (conn_states[i] == CONN_STATE_SUBSCRIBED) {
                subscribed_conns++;
            }
            
            if (ble_data_ready_flag[i]) {
                data_ready_conns++;
            }
            
            // Log individual connection state for debugging
            LOG_DBG("Conn[%d]: state=%d, frames=%d, data_ready=%d, buffered=%d",
                   i, conn_states[i], received_frames[i], 
                   ble_data_ready_flag[i], current_log_index_ram[i]);
        } else {
            free_slots++;
        }
        total_buffered_logs += current_log_index_ram[i];
    }
    
    k_mutex_unlock(&conn_mutex);
    
    //  CONNECTION HEALTH
    LOG_INF("-- CONNECTIONS --");
    LOG_INF("Active: %d/%d, Subscribed: %d, Data Ready: %d, Free: %d",
           active_conns, MAX_CONNECTIONS, subscribed_conns, data_ready_conns, free_slots);
    
    //  DATA FLOW HEALTH
    LOG_INF("-- DATA FLOW --");
    LOG_INF("Buffered logs: %d/%d (%.1f%%)", 
           total_buffered_logs, MAX_CONNECTIONS * LOGS_PER_WRITE,
           (total_buffered_logs * 100.0) / (MAX_CONNECTIONS * LOGS_PER_WRITE));
    
    // FLASH HEALTH
    LOG_INF("-- STORAGE --");
    uint32_t flash_used = flash_state.flash_logstorage_next_addr - FLASH_BASE_ADDR;
    uint32_t flash_total = FLASH_END_ADDR - FLASH_BASE_ADDR;
    float flash_percent = (flash_used * 100.0) / flash_total;
    
    LOG_INF("Flash: %d/%d cycles, Used: %lu/%lu bytes (%.1f%%)",
           flash_state.flash_datalog_write_count, FLASH_MAX_CYCLES,
           flash_used, flash_total, flash_percent);
    
    //  SYSTEM HEALTH
    LOG_INF("-- SYSTEM --");
    LOG_INF("UART: busy=%d, retries=%d/%d, start_frame=%d",
           uart_busy_flag, uart_retry_count, UART_RETRY_ATTEMPTS, uart_start_frame_send);
    LOG_INF("Scan: paused=%d, epoch_in_progress=%d", scan_paused, epoch_send_in_progress);
    
    // PERFORMANCE METRICS
    static int64_t last_uptime = 0;
    static uint32_t total_connections = 0;
    if (last_uptime > 0) {
        float hours = now / (1000.0 * 3600.0);
        float conns_per_hour = total_connections / hours;
        LOG_INF("Uptime: %.1f hours, Total conns: %lu (%.1f/hour)",
               hours, total_connections, conns_per_hour);
    } else {
        LOG_INF("Uptime: %lld seconds", now / 1000);
    }
    last_uptime = now;
    
    // Track total connections (rough estimate)
    total_connections += active_conns;
    
    //  ALERT CONDITIONS
    if (free_slots == 0) {
        LOG_WRN("  NO FREE CONNECTION SLOTS AVAILABLE");
    }
    
    if (flash_percent > 80.0) {
        LOG_WRN("  FLASH USAGE HIGH: %.1f%%", flash_percent);
    }
    
    if (uart_retry_count >= UART_RETRY_ATTEMPTS) {
        LOG_WRN(" UART RETRIES EXHAUSTED: %d/%d", uart_retry_count, UART_RETRY_ATTEMPTS);
    }
    
    if (total_buffered_logs >= (MAX_CONNECTIONS * LOGS_PER_WRITE * 0.8)) {
        LOG_WRN("  BUFFER USAGE HIGH: %d logs", total_buffered_logs);
    }
    
    LOG_INF("==========================================================================================");
    LOG_INF("\n");
}

// Heap listener callback for allocations
static void heap_alloc_cb(uintptr_t heap_id, void *mem, size_t bytes)
{
    total_allocated += bytes;
    LOG_INF("HEAP ALLOC: %p, %zu bytes, total alloc: %zu", mem, bytes, total_allocated);
}

// Heap listener callback for frees  
static void heap_free_cb(uintptr_t heap_id, void *mem, size_t bytes)
{
    total_freed += bytes;
    LOG_INF("HEAP FREE: %p, %zu bytes, total freed: %zu", mem, bytes, total_freed);
}

// Define heap listeners
HEAP_LISTENER_ALLOC_DEFINE(alloc_listener, HEAP_ID_LIBC, heap_alloc_cb);
HEAP_LISTENER_FREE_DEFINE(free_listener, HEAP_ID_LIBC, heap_free_cb);

static void setup_heap_leak_detection(void)
{
    // Register the listeners
    heap_listener_register(&alloc_listener);
    heap_listener_register(&free_listener);
    
    LOG_INF("Heap leak detection initialized");
}

static void check_for_leaks(void)
{
    static int64_t last_leak_check = 0;
    int64_t now = k_uptime_get();
    
    // Check every 30 seconds
    if (now - last_leak_check < 30000) {
        return;
    }
    last_leak_check = now;
    LOG_INF("=================================================================================================");
    if (total_allocated != total_freed) {
        LOG_ERR("MEMORY LEAK DETECTED: allocated=%zu, freed=%zu, LEAK=%zu bytes",
                total_allocated, total_freed, total_allocated - total_freed);
    LOG_INF("=================================================================================================");
    } else {
        LOG_INF("=================================================================================================");
        LOG_INF("Memory OK - allocated: %zu, freed: %zu", total_allocated, total_freed);
        LOG_INF("=================================================================================================");
    }
}

/* Helper function to reset all connection slots */
static void reset_all_connections(void)
{
    //k_mutex_lock(&conn_mutex, K_FOREVER);
    
    LOG_INF("Resetting all connection slots (reached 4 connections)");
    
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_pool[i]) {
            // Unsubscribe if subscribed
            /*if (conn_states[i] == CONN_STATE_SUBSCRIBED) {
                int unsub_err = bt_gatt_unsubscribe(conn_pool[i], &subscribe_params[i]);
                if (unsub_err) {
                    LOG_ERR("Unsubscribe failed for slot %d: %d", i, unsub_err);
                } else {
                    LOG_DBG("Unsubscribed for slot %d", i);
                }
            }*/
            
            // Disconnect if connected
           /* if (conn_states[i] != CONN_STATE_FREE) {
                bt_conn_disconnect(conn_pool[i], BT_HCI_ERR_REMOTE_USER_TERM_CONN);
            }*/
            
            // Cleanup connection
            cleanup_connection(i);
        }
    }
    
   // k_mutex_unlock(&conn_mutex);
    
    // Resume scanning after reset
    int scan_err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
    if (scan_err) {
        LOG_ERR("Failed to resume scanning after reset (err %d)", scan_err);
    } else {
        LOG_INF("Scanning resumed after resetting all slots");
    }
}

// Fix the find_free_connection_slot function
static int find_free_connection_slot(void)
{
   // k_mutex_lock(&conn_mutex, K_FOREVER);
    
    // First, check for completely free slots
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_states[i] == CONN_STATE_FREE && conn_pool[i] == NULL) {
           // k_mutex_unlock(&conn_mutex);
            return i;
        }
    }
    
   // k_mutex_unlock(&conn_mutex);
    return -1;
}

// Add better connection state management
static bool is_connection_slot_available(void)
{
  //  k_mutex_lock(&conn_mutex, K_FOREVER);
    
    int active_connections = 0;
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_states[i] != CONN_STATE_FREE) {
            active_connections++;
        }
    }
    
   // k_mutex_unlock(&conn_mutex);
    
    LOG_DBG("Active connections: %d/%d", active_connections, MAX_CONNECTIONS);
    return (active_connections < MAX_CONNECTIONS);
}

static int find_connection_index(struct bt_conn *conn)
{
    if (!conn) return -1;
    
    //k_mutex_lock(&conn_mutex, K_FOREVER);
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_pool[i] == conn) {
          //  k_mutex_unlock(&conn_mutex);
            return i;
        }
    }
   // k_mutex_unlock(&conn_mutex);
    return -1;
}

/*static void cleanup_connection(int conn_index)
{
  //  LOG_INF("=== HEAP STATUS - CLEANUP CONN %d START ===", conn_index);
   // LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
          // total_allocated, total_freed, total_allocated - total_freed);

    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        return;
    }

    LOG_INF("Cleaning up connection slot %d", conn_index);

    // Unsubscribe first if subscribed
    if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED) {
        int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
        if (unsub_err && unsub_err != -EINVAL) {
            //LOG_ERR("Unsubscribe failed for slot %d: %d", conn_index, unsub_err);
        }
    }

    // Clear connection state
    conn_states[conn_index] = CONN_STATE_FREE;

     // Release connection reference
   //  /*if (conn_pool[conn_index]) {
    //    bt_conn_unref(conn_pool[conn_index]);
       // conn_pool[conn_index] = NULL;
   // }
    conn_pool[conn_index] = NULL;
    received_frames[conn_index] = 0;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;
    all_frames_received[conn_index] = false;
      // FIX: CRITICAL - Reset buffer index for this connection
      current_log_index_ram[conn_index] = 0;
      // FIX: Clear the buffer for this connection
      memset(log_buffer[conn_index], 0, LOGS_PER_WRITE * LOG_SIZE);
      memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);

    //conn_pool[conn_index] = NULL;
    // Reset BLE handles
    my_char_handle[conn_index] = 0;
    my_cccd_handle[conn_index] = 0;
    memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));

    LOG_INF("Connection slot %d cleaned up successfully", conn_index);

  //  LOG_INF("=== HEAP STATUS - CLEANUP CONN %d END ===", conn_index);
  //  LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
    //       total_allocated, total_freed, total_allocated - total_freed);
}*/

/*static void cleanup_connection(int conn_index)
{
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        return;
    }

    LOG_INF("Cleaning up connection slot %d", conn_index);

    // Unsubscribe first if subscribed
    if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED) {
        int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
        if (unsub_err && unsub_err != -EINVAL) {
            //LOG_ERR("Unsubscribe failed for slot %d: %d", conn_index, unsub_err);
        }
    }

      // FIX #1: Reset discover_params to prevent reuse
      memset(&discover_params[conn_index], 0, sizeof(discover_params[conn_index]));
    
      // FIX #2: Cancel pending MTU exchange work
      k_work_cancel_delayable(&mtu_exchange_work[conn_index].work);

    // Clear connection state
    conn_states[conn_index] = CONN_STATE_FREE;
    received_frames[conn_index] = 0;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;
    all_frames_received[conn_index] = false;
    current_log_index_ram[conn_index] = 0;

    // Clear connection reference
   /*(if (conn_pool[conn_index]) {
    //    bt_conn_unref(conn_pool[conn_index]);
       // conn_pool[conn_index] = NULL;
   // }
    conn_pool[conn_index] = NULL;
    // Reset BLE handles
    my_char_handle[conn_index] = 0;
    my_cccd_handle[conn_index] = 0;
    memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));

    LOG_INF("Connection slot %d cleaned up successfully", conn_index);
}*/


static void cleanup_connection(int conn_index)
{
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        return;
    }

    LOG_INF("Cleaning up connection slot %d (preserving %d/%d logs)", 
           conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);

    // Unsubscribe if subscribed
    if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED && conn_pool[conn_index]) {
        int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
        if (unsub_err && unsub_err != -EINVAL) {
            LOG_DBG("Unsubscribe failed for slot %d: %d", conn_index, unsub_err);
        }
    }

    // Cancel pending work
    k_work_cancel_delayable(&mtu_exchange_work[conn_index].work);

    // Release connection reference
    if (conn_pool[conn_index]) {
        bt_conn_unref(conn_pool[conn_index]);
        conn_pool[conn_index] = NULL;
    }

    // Clear connection state BUT KEEP THE BUFFER
    conn_states[conn_index] = CONN_STATE_FREE;
    received_frames[conn_index] = 0;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;
    all_frames_received[conn_index] = false;
    
    //  CRITICAL CHANGE: DON'T reset current_log_index_ram[conn_index]
    //  CRITICAL CHANGE: DON'T clear log_buffer[conn_index]
    // This preserves partial logs for the next device that uses this slot
    
    // Only clear temporary frame buffer
    memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);

    // Reset BLE handles
    my_char_handle[conn_index] = 0;
    my_cccd_handle[conn_index] = 0;
    memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));

    LOG_INF("Connection slot %d freed (still has %d/%d logs buffered)", 
           conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);
}


/*static void cleanup_connection(int conn_index)
{
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        return;
    }

    LOG_INF("Cleaning up connection slot %d", conn_index);

    // Cancel any pending per-connection delayed work (MTU exchange etc.)
    k_work_cancel_delayable(&mtu_exchange_work[conn_index].work);

    // If subscribed, try to unsubscribe (safe to ignore -EINVAL)
    if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED) {
        if (conn_pool[conn_index]) {
            int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
            if (unsub_err && unsub_err != -EINVAL) {
                LOG_WRN("Unsubscribe failed for slot %d: %d", conn_index, unsub_err);
            }
        }
    }

    // Clear the subscribe and discover param structs to avoid later callbacks referencing them
    memset(&subscribe_params[conn_index], 0, sizeof(subscribe_params[conn_index]));
    memset(&discover_params[conn_index], 0, sizeof(discover_params[conn_index]));
    memset(&exchange_params[conn_index], 0, sizeof(exchange_params[conn_index]));
    memset(&write_params[conn_index], 0, sizeof(write_params[conn_index]));

    // Release connection reference (VERY IMPORTANT)
    if (conn_pool[conn_index]) {
        bt_conn_unref(conn_pool[conn_index]);
        conn_pool[conn_index] = NULL;
    }

    // Reset stored address (optional)
    memset(&conn_addresses[conn_index], 0, sizeof(conn_addresses[conn_index]));

    // Reset connection state and all per-connection buffers/flags
    conn_states[conn_index] = CONN_STATE_FREE;
    received_frames[conn_index] = 0;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;
    all_frames_received[conn_index] = false;
    current_log_index_ram[conn_index] = 0;

    // Clear buffers
    memset(log_buffer[conn_index], 0, LOGS_PER_WRITE * LOG_SIZE);
    memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);

    // Reset handles and client struct
    my_char_handle[conn_index] = 0;
    my_cccd_handle[conn_index] = 0;
    memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));

    LOG_INF("Connection slot %d cleaned up successfully", conn_index);

    // Make sure scanning resumes (do after giving the stack a short breather)
    k_work_reschedule(&scan_resume_work, K_MSEC(100));
}*/

// In your main loop, add:
static void monitor_connection_resources(void)
{
    static int64_t last_monitor_time = 0;
    int64_t now = k_uptime_get();
    
    if (now - last_monitor_time < 10000) { // Every 10 seconds
        return;
    }
    last_monitor_time = now;

    int active_conns = 0;
    int free_slots = 0;
    
  //  k_mutex_lock(&conn_mutex, K_FOREVER);
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_states[i] != CONN_STATE_FREE) {
            active_conns++;
        } else {
            free_slots++;
        }
    }
   // k_mutex_unlock(&conn_mutex);
    
    LOG_INF("Connection status: %d active, %d free slots", active_conns, free_slots);
    
    // If no free slots for extended period, force cleanup of oldest connection
    if (free_slots == 0 && active_conns > 0) {
        LOG_WRN("No free connection slots available, may need to force cleanup");
    }
}


// Handlers (as above) 
static void uart_retry_timer_timeout(struct k_timer *timer_id) 
{ 
    uart_start_frame_send = true;
    uart_retry_timer_started = false;
    LOG_INF("UART Retry timer timeout");
}

static void uart_retry_timer_stopped(struct k_timer *timer_id)
{

}


static void reset_timer_timeout(struct k_timer *timer_id)  
{
   reset_timer_count_chk++;
   if(reset_timer_count_chk == RESET_DEVICE_CNT)
   {
     reset_timer_count_chk  = 0;
     device_reset_flag = true;
   }
}   

static void reset_timer_stopped(struct k_timer *timer_id)  
{

}   



static void uart_resp_timeout_handle(struct k_timer *timer_id) 
{ 
    uart_response_timeout_flag = true;
    LOG_INF(" UART resp. timer timeout");
}

static void uart_resp_timeout_stop(struct k_timer *timer_id)
{
  LOG_INF(" UART response timer stopped before timeout...");
}


void app_timers_init(void)
{
    // Initialize both timers with their handlers 
    k_timer_init(&uart_retry_timer, uart_retry_timer_timeout, uart_retry_timer_stopped);
    k_timer_init(&reset_timer,      reset_timer_timeout,      reset_timer_stopped);
    k_timer_init(&uart_res_timeout_timer,      uart_resp_timeout_handle,      uart_resp_timeout_stop); 
}


// Start/stop wrappers for UART retry timer
void app_uart_retry_timer_start(void)
{
    // Fire once after 1 minute 
    k_timer_start(&uart_retry_timer, K_MINUTES(1), K_NO_WAIT);
    uart_retry_timer_started = true;
    LOG_INF(" UART Retry TMR started...");
}

void app_uart_retry_timer_stop(void)
{
    k_timer_stop(&uart_retry_timer);
}


// Start/stop wrappers for reset timer
void app_reset_timer_start(void)
{
    k_timer_start(&reset_timer, K_MINUTES(1), K_NO_WAIT);
}

void app_reset_timer_stop(void)
{
    k_timer_stop(&reset_timer);
}

// Start/stop wrappers for UART response timeout timer
void uart_response_timer_start(void)
{
    k_timer_start(&uart_res_timeout_timer, K_SECONDS(15), K_NO_WAIT);
    uart_res_tmr_started_flag = true;
    LOG_INF(" UART resp. timer stared...");
}

void uart_response_timer_stop(void)
{
    k_timer_stop(&uart_res_timeout_timer);
   // LOG_INF("uart_response_timer_stopped...");
   uart_res_tmr_started_flag = false;
   
}

 //**************************************************************************** */

void get_rtc_cal_epoch_fwrire()
{
     // Get RTC time
	 struct rtc_time current_time;
	 if (rtc_get_time(rtc_dev, &current_time) != 0) {
		 epoch_send_in_progress = false;
		 return;
	 }
 
         struct tm tm_time = {
		 .tm_year = current_time.tm_year,  // Years since 1900
		 .tm_mon  = current_time.tm_mon,     // 0-11
		 .tm_mday = current_time.tm_mday,
		 .tm_hour = current_time.tm_hour,
		 .tm_min  = current_time.tm_min,
		 .tm_sec  = current_time.tm_sec
	 };


	 time_t epoch_time = mktime(&tm_time);
	 //uint32_t epoch_32bit = (uint32_t)epoch_time;
     flash_state.rtc_calender_epoch = (uint32_t)epoch_time;
     LOG_INF(" -------------- CURRENT RTC CAL in Scanner : %d  -------------------",flash_state.rtc_calender_epoch);
}

// Update these after loading parameters
static void read_flash_params(void) 
{   
    memset(&read_flash_buff,0,sizeof(read_flash_buff));
    err = flash_read(flash_dev, FLASH_PARAM_ADDR, read_flash_buff, sizeof(read_flash_buff));
    if (err) {
        LOG_ERR("Flash read failed during verification: %d", err);
        return err;
    }
    else
    {
        if((read_flash_buff[0] == 0xffffffff) && (read_flash_buff[1] == 0xffffffff) && (read_flash_buff[2] == 0xffffffff))
        {
            // Assign default/Initial values to variables
            flash_state.flash_logstorage_next_addr = FLASH_BASE_ADDR;
            flash_state.flashlog_read_addr = FLASH_BASE_ADDR;
            flash_state.flash_datalog_write_count = 0;
            get_rtc_cal_epoch_fwrire(); // function get current epoch time and save in epoch variable
            // Fill flash write param buffer 
            flash_wr_params[0] = flash_state.flash_logstorage_next_addr;
            flash_wr_params[1] = flash_state.flashlog_read_addr;
            flash_wr_params[2] = flash_state.flash_datalog_write_count;
            flash_wr_params[3] = flash_state.rtc_calender_epoch;
            flash_wr_params[4] = 0;
            flash_wr_params[5] = 0;
            // write default params to internal flash
            err = flash_write(flash_dev, FLASH_PARAM_ADDR, flash_wr_params, sizeof(flash_wr_params));
            if (err) 
            {
              LOG_ERR("Failed to write params to flash: %d", err);
              return err;
            }
            else
            {
               // LOG_INF("\n Flash Param Write Success with err code :  %d",err);
            }
        }
        else
        {
            // Assign vlaues read from flash to variable parameters
            flash_state.flash_logstorage_next_addr = read_flash_buff[0];
            flash_state.flashlog_read_addr = read_flash_buff[1];
            flash_state.flash_datalog_write_count = read_flash_buff[2];
            flash_state.rtc_calender_epoch = read_flash_buff[3];
            flash_state.print_scan_device_count = read_flash_buff[4];
            flash_state.printf_uart_send_datalaog_cnt = read_flash_buff[5];

            // Set RTC from received epoch
            set_rtc_from_epoch(flash_state.rtc_calender_epoch);
           // LOG_INF("Parameter values read from flash : flash_write_addr=0x%08X, flash_read_addr=0x%08X, flash_wr_count=%d",
              //         flash_state.flash_logstorage_next_addr, flash_state.flashlog_read_addr, flash_state.flash_datalog_write_count);
            
        }
    }  
}

static void write_flash_params(void) 
{
   // Fill flash write param buffer 
   flash_wr_params[0] = flash_state.flash_logstorage_next_addr;
   flash_wr_params[1] = flash_state.flashlog_read_addr;
   flash_wr_params[2] = flash_state.flash_datalog_write_count;
    
   // write default params to internal flash
   err = flash_write(flash_dev, FLASH_PARAM_ADDR, flash_wr_params, sizeof(flash_wr_params));
   if (err) 
   {
      //LOG_ERR("Failed to write params: %d", err);
      return err;
   }
   else
   {
      //LOG_INF("\n Flash Param Write Success with err code :  %d",err);
   }

   // flash read back for confirmation write successful
   memset(&read_flash_buff,0,sizeof(read_flash_buff));
   err = flash_read(flash_dev, FLASH_PARAM_ADDR, read_flash_buff, sizeof(read_flash_buff));
    if (err) 
    {
       // LOG_ERR("Flash read failed during verification: %d", err);
        return err;
    }
    else
    { 
      //LOG_INF("Flash readback after write : flash_write_addr=0x%08X, flash_read_addr=0x%08X, flash_wr_count=%d",
        //               flash_state.flash_logstorage_next_addr, flash_state.flashlog_read_addr, flash_state.flash_datalog_write_count);
             
    }



}



static void system_reset_handler(void) {
    LOG_INF("System reset requested, storing flash parameters");
    
    // Store current parameters before reset
    int err = flash_params_store();
    if (err) {
        //LOG_ERR("Failed to store flash params before reset: %d", err);
    } else {
       // LOG_INF("Flash parameters stored successfully before reset");
    }
    
    k_sleep(K_MSEC(100));
    sys_reboot(SYS_REBOOT_COLD);
}

static void check_system_reset(void) {
    int64_t now = k_uptime_get();
    if ((now - last_check_ms) < SYSTEM_RESET_CHECK_INTERVAL_MS) {
        return;
    }
    last_check_ms = now;

    if ((now - boot_time_ms) >= SYSTEM_RESET_INTERVAL_MS) {
        pause_scan();
        system_reset_handler();
    }
}

void init_reset_timer(void)
{
    boot_time_ms = k_uptime_get();
    last_check_ms = boot_time_ms;
}

/* WDT event handler */
static void wdt_handler(const struct device *wdt_dev, int channel_id)
{
    //LOG_ERR("Watchdog timeout! System will reset.");
}

/* Initialize WDT */
static int wdt_init(void)
{
    int err;
    
    wdt_dev = DEVICE_DT_GET(DT_ALIAS(wdt0));
    if (!device_is_ready(wdt_dev)) {
       // LOG_ERR("Watchdog device not ready");
        return -ENODEV;
    }

    struct wdt_timeout_cfg wdt_config = {
        .window.min = 0,
        .window.max = WDT_TIMEOUT_MS,
        .callback = wdt_handler,
        .flags = WDT_FLAG_RESET_SOC
    };

    wdt_channel_id = wdt_install_timeout(wdt_dev, &wdt_config);
    if (wdt_channel_id < 0) {
        //LOG_ERR("Watchdog install timeout failed: %d", wdt_channel_id);
        return wdt_channel_id;
    }

    err = wdt_setup(wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG);
    if (err) {
        //LOG_ERR("Watchdog setup failed: %d", err);
        return err;
    }

    //LOG_INF("Watchdog initialized with timeout: %d ms", WDT_TIMEOUT_MS);
    return 0;
}

/* Feed WDT */
static void feed_watchdog(void)
{
   wdt_feed(wdt_dev, wdt_channel_id);
}



 void chk_data_epoch_ack_flag_set()
{
    // ★★★ CRITICAL: Only process if UART operation is active ★★★
    if (!uart_operation_active) {
        LOG_DBG("Ignoring UART data - no active session");
        memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
        return;
    }

    // Check for data ACK (B1 01 00 00)
    if ((uart_repsonse_data_varify[0] == UART_DATASEND_ACK_BYTE_1) && 
        (uart_repsonse_data_varify[1] == UART_DATASEND_ACK_BYTE_2) && 
        (uart_repsonse_data_varify[2] == UART_DATASEND_ACK_BYTE_3) && 
        (uart_repsonse_data_varify[3] == UART_DATASEND_ACK)) {
        // ACK for start frame
        uart_datalogs_send_ack_flag = true;
        LOG_DBG("Data ACK received");
    }
    // Check for data NACK (B1 01 00 55)
    else if ((uart_repsonse_data_varify[0] == UART_DATASEND_ACK_BYTE_1) && 
             (uart_repsonse_data_varify[1] == UART_DATASEND_ACK_BYTE_2) && 
             (uart_repsonse_data_varify[2] == UART_DATASEND_ACK_BYTE_3) && 
             (uart_repsonse_data_varify[3] == UART_DATASEND_NACK)) {
        // NACK - STM32 busy
        uart_busy_flag = true;
        LOG_DBG("Data NACK received");
    }
    // Check for single log ACK (C1 xx xx xx ...)
    else if (uart_repsonse_data_varify[0] == CMP_VALID_DATA_BYTE) {
        // ACK for 10 logs sent
        uart_single_log_ack_flag = true;
        LOG_DBG("Single log ACK received");
    }
    // Check for scan resume command (D1 01)
    else if ((uart_repsonse_data_varify[0] == SCAN_RESUME_CHK_1) && 
             (uart_repsonse_data_varify[1] == SCAN_RESUME_CHK_2)) {
        scan_start_flag_check = true;
        LOG_INF("Scan start command received");
    }
    // ★★★ FIX: Ignore all other responses during UART session ★★★
    else {
        LOG_DBG("Ignoring unrecognized UART response: 0x%02X 0x%02X", 
               uart_repsonse_data_varify[0], uart_repsonse_data_varify[1]);
        // Don't set garbage flag - just clear and continue
        memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
    }
}


/*void chk_data_epoch_ack_flag_set()
{
    if((uart_repsonse_data_varify[0] == UART_DATASEND_ACK_BYTE_1) && (uart_repsonse_data_varify[1] == UART_DATASEND_ACK_BYTE_2) && (uart_repsonse_data_varify[2] == UART_DATASEND_ACK_BYTE_3) && (uart_repsonse_data_varify[3] == UART_DATASEND_ACK))
    {
        // ACK
        uart_datalogs_send_ack_flag = true;
    }
    else if((uart_repsonse_data_varify[0] == UART_DATASEND_ACK_BYTE_1) && (uart_repsonse_data_varify[1] == UART_DATASEND_ACK_BYTE_2) && (uart_repsonse_data_varify[2] == UART_DATASEND_ACK_BYTE_3) && (uart_repsonse_data_varify[3] == UART_DATASEND_NACK))
    {
        // NACK
        uart_busy_flag = true;  
    }
    else if(uart_repsonse_data_varify[0] == CMP_VALID_DATA_BYTE)  
    {
        // ACK for 10 log  and epoch on basis of start byte as : C1
       uart_single_log_ack_flag = true;
    }
    else if((uart_repsonse_data_varify[0] == SCAN_RESUME_CHK_1) && (uart_repsonse_data_varify[1] == SCAN_RESUME_CHK_2))
    {
        scan_start_flag_check = true;
        LOG_INF(" 1. SCAN STRAT FLAG : %d",scan_start_flag_check);
    }
    else 
    {
        // Garbage data received through UART
        set_uart_garbage_response_flag = true;
    }
        
}*/



/* Send UART Start Frame and Wait for Response */
/*
static int uart_send_start_frame(void)
{
    int err;
    
    LOG_INF("Sending start frame: 0x%02X 0x%02X", UART_START_FRAME_1, UART_START_FRAME_2);
    
    // Send start frame
    uart_poll_out(uart_dev, UART_START_FRAME_1);
    uart_poll_out(uart_dev, UART_START_FRAME_2);
    
    // Set expected response length for data ACK/NACK (4 bytes)
    uart_expected_length = 4;
    uart_response_received = false;
    uart_response_type = UART_RESPONSE_NONE;
    memset(uart_response_data, 0, sizeof(uart_response_data));
    
    // Wait for response with timeout
    int64_t timeout = k_uptime_get() + 1000; // 1 second timeout
    
    while (k_uptime_get() < timeout && !uart_response_received) {
        k_sleep(K_MSEC(10));
    }
    
    if (!uart_response_received) {
        LOG_ERR("UART start frame timeout");
        return -ETIMEDOUT;
    }
    
    if (uart_response_type == UART_RESPONSE_DATA_ACK) {
        LOG_INF("UART start frame ACK received");
        return 0;
    }
    else if (uart_response_type == UART_RESPONSE_DATA_NACK) {
        LOG_INF("UART start frame NACK received - STM32 busy");
        return -EBUSY;
    }
    else {
        LOG_ERR("UART start frame invalid response type: %d", uart_response_type);
        return -EIO;
    }
}*/

/* Send UART Start Frame and Wait for Response */
/* Modified version of your existing uart_send_start_frame function */
static int uart_send_start_frame(void)
{
    // Send both bytes without delay
    uart_poll_out(uart_dev, UART_START_FRAME_1);
    uart_poll_out(uart_dev, UART_START_FRAME_2);  // If you have a second byte
    LOG_INF("SENT START FRAME : 0x%02X 0x%02X", UART_START_FRAME_1, UART_START_FRAME_2);

}

/* Add this function to set RTC from epoch */
static int set_rtc_from_epoch(uint32_t epoch_time)
{
    if (!device_is_ready(rtc_dev)) {
        LOG_ERR("RTC device not ready");
        return -ENODEV;
    }

    // Convert epoch to struct tm (using UTC)
    time_t epoch = (time_t)epoch_time;
    struct tm *tm_time = gmtime(&epoch);
    
    if (!tm_time) {
        LOG_ERR("Failed to convert epoch to time structure");
        return -EINVAL;
    }

    // Create RTC time structure
    struct rtc_time set_time = {
        .tm_year = tm_time->tm_year,  // Full year (e.g., 2025)
        .tm_mon = tm_time->tm_mon,       // 1-12
        .tm_mday = tm_time->tm_mday,
        .tm_hour = tm_time->tm_hour,
        .tm_min = tm_time->tm_min,
        .tm_sec = tm_time->tm_sec
    };

    // Set RTC time
    int err = rtc_set_time(rtc_dev, &set_time);
    if (err != 0) {
        LOG_ERR("Failed to set RTC time from epoch: %d", err);
        return err;
    }

    // Verify the time was set correctly
    struct rtc_time verify_time;
    err = rtc_get_time(rtc_dev, &verify_time);
    if (err != 0) {
        LOG_ERR("Failed to verify RTC time: %d", err);
        return err;
    }
    
    return 0;
}



int pause_scan(void)
{
    if (system_busy) {
        LOG_DBG("System already busy, scan already paused");
        return 0;
    }
    
    int err = bt_scan_stop();
    if (err == 0) {
        LOG_INF("✓ Scan Paused");
        scan_paused = true;
        system_busy = true;
        return 0;
    }
    else if (err == -EALREADY) {
        scan_paused = true;
        system_busy = true;
        LOG_INF("✓ Scan Already Paused");
        return 1;
    }
    else {
        LOG_ERR("bt_scan_stop failed (err %d)", err);
        return err;
    }
}


int resume_scan(void) 
{
    // CRITICAL: Don't resume if operations are still active
    if (uart_operation_active || flash_operation_active) {
        LOG_WRN("Cannot resume scan: UART=%d, Flash=%d", 
               uart_operation_active, flash_operation_active);
        return -EBUSY;
    }
    
    if (scan_paused) {
        int err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
        if (err == 0) {
            scan_paused = false;
            system_busy = false;
            LOG_INF("✓ Scan Resumed Successfully");
            return 0;
        } 
        else {
            LOG_ERR("Failed to start scan: %d", err);
            return err;
        }
    }
    return 0;
}





/* Scan Control Functions */
/* Change signature from void pause_scan(void) to: */
/*int pause_scan(void)
{
    int err = bt_scan_stop();
    if (err == -EALREADY) 
    {
       scan_paused = true;
       LOG_INF("Scan Already paused...");
       return 1;
    }
    if (err) 
    {
        LOG_ERR("bt_scan_stop failed (err %d)", err);
        return err;
    } 
    LOG_INF("Scan Paused....");
    scan_paused = true; 
    return 0;
}


int resume_scan(void) {
    if (scan_paused) {
        int err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
        if (err) {
            LOG_ERR("Failed to resume scan: %d", err);
			return err;
        } else {
            scan_paused = false;
            LOG_INF("Scan resumed");
			return 0;
        }
    }
}*/

/*
 static struct spi_config spi_cfg = {
    .operation = SPI_WORD_SET(8) | SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB,
    .frequency = 4000000,
    .slave = 0,
    .cs = NULL, // Manual CS control
};


static uint8_t nrf21540_read_reg(uint8_t reg_addr)
{
    uint8_t tx_buffer[2] = {0x80 | (reg_addr << 1), 0x00};
  //  uint8_t tx_buffer[2] = {0x80 , 0x00};  // 0x80: READ command, reg_addr shifted
    uint8_t rx_buffer[2] = {0};

    struct spi_buf tx_buf = {
        .buf = tx_buffer,
        .len = sizeof(tx_buffer),
    };
    struct spi_buf rx_buf = {
        .buf = rx_buffer,
        .len = sizeof(rx_buffer),
    };
    struct spi_buf_set tx_bufs = {
        .buffers = &tx_buf,
        .count = 1,
    };
    struct spi_buf_set rx_bufs = {
        .buffers = &rx_buf,
        .count = 1,
    };

    gpio_pin_set(cs_gpio_dev, CS_PIN, 0); // CS low
    int err = spi_transceive(spi_dev, &spi_cfg, &tx_bufs, &rx_bufs);
    gpio_pin_set(cs_gpio_dev, CS_PIN, 1); // CS high

    if (err) {
        LOG_INF("SPI read error: %d", err);
        return 0xFF;
    }
    LOG_INF("Read reg 0x%02X: 0x%02X", reg_addr, rx_buffer[1]);
    return rx_buffer[1];
}

static void nrf21540_write_reg(uint8_t reg_addr, uint8_t value)
{
    uint8_t tx_buffer[2] = {0xC0 | (reg_addr << 1), value};
    struct spi_buf tx_buf = {.buf = tx_buffer, .len = sizeof(tx_buffer)};
    struct spi_buf_set tx_bufs = {.buffers = &tx_buf, .count = 1};

    gpio_pin_set(cs_gpio_dev, CS_PIN, 0); // CS low
    int err = spi_write(spi_dev, &spi_cfg, &tx_bufs);
    gpio_pin_set(cs_gpio_dev, CS_PIN, 1); // CS high

    if (err) {
        LOG_INF("SPI write error: %d", err);
    } else {
        LOG_INF("Wrote 0x%02X to reg 0x%02X", value, reg_addr);
    }
}



   //without setting tx pin because we have tp set through gpio pin



*/

 /* LED Functions */
 void blink_timer_handler(struct k_timer *timer_id) {
	 static bool led_state;
	 gpio_pin_set(led_dev, LED_PIN, (int)led_state);
	 //LOG_INF("LED %s", led_state ? "ON" : "OFF");
	 led_state = !led_state;
 }
 
 void init_led(void) {
	 led_dev = DEVICE_DT_GET(GPIO0_NODE);
	 if (!device_is_ready(led_dev)) {
		 LOG_ERR("LED device not ready");
		 return;
	 }
 
	 gpio_pin_configure(led_dev, LED_PIN, GPIO_OUTPUT_ACTIVE);
	 k_timer_init(&blink_timer, blink_timer_handler, NULL);
	 k_timer_start(&blink_timer, K_MSEC(BLINK_INTERVAL_MS), K_MSEC(BLINK_INTERVAL_MS));
 }
 
 /* RTC Functions */
 void print_current_time(void) {
	 if (!device_is_ready(rtc_dev)) {
		 LOG_ERR("RTC device not ready");
		 return;
	 }
 
	 struct rtc_time now;
	 if (rtc_get_time(rtc_dev, &now) == 0) {
		 LOG_INF("Current time: %04d-%02d-%02d %02d:%02d:%02d",
			   now.tm_year+1900, now.tm_mon+1, now.tm_mday,
			   now.tm_hour, now.tm_min, now.tm_sec);
	 }
 }
 

/*static void rtc_tick_callback(const struct device *dev, void *user_data) 
{
    // This function will be called every second (on tick increment)
    rtc_tick_cnt++;
    //LOG_INF("%%%%%%%%%% rtc_tick_cnt  : %d %%%%%%%%%%%%%",rtc_tick_cnt);
    if(rtc_tick_cnt == RTC_TICK_CNT_CHECK)
    {
            
            rtc_tick_cnt = 0;
            rtc_tick_cycle_per_minute++;
            LOG_INF("rtc_tick_cycle_per_minute  : %d",rtc_tick_cycle_per_minute);
            if(rtc_tick_cycle_per_minute == UPADTE_PERIODIC_FLASH_PARAMS_CNT)
            {
                rtc_tick_cycle_per_minute = 0;
                if((uart_res_tmr_started_flag == false) && (ble_comm_check_flag == false))
                {
                  set_periodic_flash_params_update_flag = true;
                } 
                else
                {
                    LOG_INF(" PERIODIC FLASH PARAMS NOT UPDATED , DUE TO UART RES. TMR OR BLE CONN. FLAG SET...");
                }
            }
    } 
}*/


 void init_rtc_calender(void) {
	 if (!device_is_ready(rtc_dev)) {
		 LOG_ERR("RTC device not ready");
		 return;
	 }
     
     time_t epoch = 1763702196; // If setting RTC calender using epoch, no need to add/substarct year/month manually
	 struct tm *tm = gmtime(&epoch);
	 struct rtc_time set_time = {
		 .tm_year = tm->tm_year,
		 .tm_mon = tm->tm_mon,
		 .tm_mday = tm->tm_mday,
		 .tm_hour = tm->tm_hour,
		 .tm_min = tm->tm_min,
		 .tm_sec = tm->tm_sec
	 };

	 if (rtc_set_time(rtc_dev, &set_time) != 0) {
		 LOG_ERR("Failed to set RTC time");
	 }

     // Register the tick callback
    /*if (rtc_update_set_callback(rtc_dev, rtc_tick_callback, NULL) != 0) 
    {
        LOG_ERR("Failed to set RTC update callback");
    }*/
 }


/* Clear Flash Data */
static int clear_flash_data(void) {
    /*LOG_INF("Clearing flash data from 0x%08X to 0x%08X", 
           FLASH_BASE_ADDR, FLASH_END_ADDR);*/
    
    // Erase the entire flash region
    //int err = flash_erase(flash_dev, FLASH_BASE_ADDR, FLASH_END_ADDR - FLASH_BASE_ADDR); // erases from 65000 to 7e000 excluding 7f000 page
    int err = flash_erase(flash_dev, FLASH_BASE_ADDR, FLASH_ERASE_SIZE); // erases from 65000 to 7e000 including 7f000 page
    if (err) {
        LOG_ERR("Flash erase failed during cleanup: %d", err);
        return err;
    }
    
    k_sleep(K_MSEC(500));  // Wait for erase completion
    
    // Verify erase operation
    uint8_t verify_buf[64];
    err = flash_read(flash_dev, FLASH_BASE_ADDR, verify_buf, sizeof(verify_buf));
    if (err) {
        LOG_ERR("Flash read failed during verification: %d", err);
        return err;
    }
    
    for (int i = 0; i < sizeof(verify_buf); i++) {
        if (verify_buf[i] != 0xFF) {
            LOG_ERR("Flash erase verification failed at byte %d: 0x%02X", i, verify_buf[i]);
            return -EIO;
        }
    }
    
    //LOG_INF("Flash data cleared successfully");
    return 0;
}


static void handle_uart_start_frame_send(void) 
{
    if (!uart_start_frame_send && 
        flash_state.flash_datalog_write_count != FLASH_MAX_CYCLES) {
        return;
    }
    LOG_INF("\n");
    LOG_INF("════════════════════════════════════════════════");
    LOG_INF("  UART TRANSMISSION STARTING");
    LOG_INF("════════════════════════════════════════════════");
    LOG_INF("\n");

    uart_start_frame_send = false;
    flash_state.flash_datalog_write_count = 0;
    
    // ★★★ CRITICAL: Set UART busy flags BEFORE any operations ★★★
    uart_operation_active = true;
    system_busy = true;
    
    // Force pause with verification
    int pause_err = pause_scan();
    if (pause_err != 0 && pause_err != 1) {
        LOG_ERR("Failed to pause scan for UART: %d", pause_err);
    }
    
    // Delay to ensure scan fully stopped
    k_msleep(100);
    
    // Now send start frame
    uart_send_start_frame();
    uart_response_timer_start();
    memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
    
    LOG_INF("UART start frame sent, waiting for response...");
}


// Update flash_params_init to handle parameter validation like main.c
static int flash_params_init(void) {
    int err;
    uint8_t read_buf[sizeof(struct flash_params)];
    
    k_sleep(K_MSEC(100));
    
    // Try to read existing parameters
    err = flash_read(flash_dev, FLASH_PARAM_ADDR, read_buf, sizeof(read_buf));
    
    if (err == 0) {
        struct flash_params temp_params;
        memcpy(&temp_params, read_buf, sizeof(temp_params));
        
        // Validate parameters like main.c does
        if (temp_params.flash_logstorage_next_addr >= FLASH_BASE_ADDR &&
            temp_params.flash_logstorage_next_addr <= FLASH_END_ADDR &&
            temp_params.flash_datalog_write_count <= FLASH_MAX_CYCLES &&
            temp_params.flash_logstorage_next_addr != 0xFFFFFFFF) {
            
            // Parameters are valid - load them
            memcpy(&flash_state, &temp_params, sizeof(flash_state));
            
            // Reset RAM-only index
           // current_log_index_ram = 0;
           memset(current_log_index_ram, 0, sizeof(current_log_index_ram));  // Reset the pointer Buffer
            
            //LOG_INF("Loaded flash params: write_addr=0x%08X, read_addr=0x%08X, cycle_count=%d",
             //      flash_state.flash_logstorage_next_addr, flash_state.flashlog_read_addr, flash_state.flash_datalog_write_count);
            
            return 0;
        }
    }
    
    // Initialize new parameters (like main.c's else case)
    memset(&flash_state, 0, sizeof(flash_state));
    flash_state.flash_logstorage_next_addr = FLASH_BASE_ADDR;
    flash_state.flashlog_read_addr = FLASH_BASE_ADDR;
    flash_state.flash_datalog_write_count = 0;
   // flash_state.reset_count = 1;
   // flash_state.last_reset_timestamp = k_uptime_get();
    
   // current_log_index_ram = 0;
   memset(current_log_index_ram, 0, sizeof(current_log_index_ram));  // Reset the pointer Buffer
    
    //LOG_INF("Initialized new flash params");
    
    // Store new parameters
    return flash_params_store();
}


static int flash_params_store(void) {
    // **************************** SUVARNA, 17th NOV 2025, Added for testing, remove it later ****************
    /*LOG_INF(" Reading flash params before erasing...");
    read_flash_params(); */
   // ************************************************

    get_rtc_cal_epoch_fwrire();
    uint8_t write_buf[sizeof(struct flash_params)];
    memcpy(write_buf, &flash_state, sizeof(flash_state));
    
    // Erase parameter page first
    int err = flash_erase(flash_dev, FLASH_PARAM_ADDR, FLASH_PAGE_SIZE);
    if (err) {
        LOG_ERR("Failed to erase param page: %d", err);
        return err;
    }
    
    k_sleep(K_MSEC(100));
    
    // Write parameters (excluding RAM-only current_log_index)
    err = flash_write(flash_dev, FLASH_PARAM_ADDR, write_buf, sizeof(write_buf));
    if (err) {
        LOG_ERR("Failed to write params: %d", err);
        return err;
    }
    
    LOG_INF("Flash PARAMS Updated as: next write addr=0x%08X, next read addr=0x%08X, flash wr cycle count=%d, RTC CAL epoch : %d \n SCANNER LOG COUNT : %d, UART SEND LOG COUNT : %d",
           flash_state.flash_logstorage_next_addr, flash_state.flashlog_read_addr, flash_state.flash_datalog_write_count,flash_state.rtc_calender_epoch,flash_state.print_scan_device_count,flash_state.printf_uart_send_datalaog_cnt);
    return 0;
}



static int uart_send_stored_logs(void)
{
    int err;
    uint8_t read_buf[LOG_SIZE] = {0};
    uint32_t current_addr = flash_state.flashlog_read_addr;
    int logs_sent = 0;

    // Read and send logs
    if(current_addr < flash_state.flash_logstorage_next_addr) {
        //LOG_INF("Reading log from address: 0x%08X", current_addr);
        for(int i=0;i<UART_SEND_DATALOGS;i++)
        {
        // Read log from flash
        err = flash_read(flash_dev, current_addr, read_buf, LOG_SIZE);
        if (err) {
          //  LOG_ERR("Failed to read log at 0x%08X: %d", current_addr, err);
            return err;
        }

        // Send log via UART
        for (int i = 0; i < LOG_SIZE; i++) {
            uart_poll_out(uart_dev, read_buf[i]);
        }
        uint16_t current_packet_counter = ((read_buf[13] << 8) | read_buf[14]);  
        uint32_t print_epoch_from_tag = ((read_buf[15] << 24) | (read_buf[16] << 16) | (read_buf[17] << 8) | read_buf[18]);
        for(int i=1;i<10;i++)
        {
          current_device_name[i-1] =  read_buf[i];
        }
        
        LOG_INF("%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% Device name : %s PACKET COUNTER : %d and epoch_from_tag : %d %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%",current_device_name,current_packet_counter,print_epoch_from_tag);     
		memset(&current_device_name,0,sizeof(current_device_name));
        
       // Store last 4 byte of data from sent log for data sent ack check
       for(int i=0;i<4;i++)
       {
         uart_singlelog_ack_chk[i] = read_buf[i+1008];
       }
    
    
        //flash_state.printf_uart_send_datalaog_cnt++;
        k_msleep(500);
        
       // LOG_INF("Successfully sent log from 0x%08X", current_addr);
        logs_sent++;
        
        // Update read pointer
        //flash_state.flashlog_read_addr = current_addr + LOG_SIZE;
        //current_addr = flash_state.flashlog_read_addr;
        current_addr = current_addr + LOG_SIZE; 
        memset(&read_buf,0,sizeof(read_buf));
       }
    }
    
    
    //LOG_INF("Successfully sent from addr : 0x%08X and count is : %d ", current_addr,logs_sent);
    /*flash_params_store();
    k_sleep(K_MSEC(20));

    uart_expected_length = 5;
    uart_response_received = false;
    uart_response_type = UART_RESPONSE_NONE;*/
    //memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
   
}

void erase_flash_pages()
{
    err = clear_flash_data();
       if( err != 0)
       {
         err = clear_flash_data();
         if(err != 0)
         {
            err = clear_flash_data();
            if(err != 0)
            {
                //LOG_INF(" Fail to erase flash for next datalogs after 3 retry");
            }
         }
       }

       flash_state.flash_logstorage_next_addr = FLASH_BASE_ADDR;
       flash_state.flashlog_read_addr = FLASH_BASE_ADDR;
       flash_state.flash_datalog_write_count = 0;
       flash_params_store();
}

/*static int flash_write_buffered_logs_for_connection(int conn_index); {
    if (epoch_wr_counter_check < LOGS_PER_WRITE) {
       // LOG_INF("Not enough logs to write (%d/%d)", 
          //     current_log_index_ram, LOGS_PER_WRITE);
        return 0;
    }

     if (flash_state.flash_logstorage_next_addr  > FLASH_END_ADDR)        
    {
       //LOG_WRN("Flash memory reached end, wrapping to base 0x%08X", FLASH_BASE_ADDR);
       // *************** 16 sep 25, added for flash erase retry*****
       erase_flash_pages();
       uart_retry_cnt_for_last_logs = 0;
       //********************************************************** 
       
    }


   // LOG_INF("Writing %d logs to flash at 0x%08X", LOGS_PER_WRITE, flash_state.flash_logstorage_next_addr);

    for (int i = 0; i < LOGS_PER_WRITE; i++) {
        uint32_t write_addr = flash_state.flash_logstorage_next_addr + (i * LOG_SIZE);


		
	 
	 // Debug: print first few bytes of the log
	 //LOG_INF("Log %d data: %02X %02X %02X %02X ...", i,
			//log_buffer[i][0], log_buffer[i][1], log_buffer[i][2], log_buffer[i][3]);
	 
         err = flash_write(flash_dev, write_addr,  log_buffer[conn_index][i], LOG_SIZE);
        if (err != 0) 
        {
              // 16 sep 2025, added for flash write retry in case of fail to write in previous attempt **************
           err = flash_write(flash_dev, write_addr,  log_buffer[conn_index][i], LOG_SIZE);
           if(err != 0)
           {
              err = flash_write(flash_dev, write_addr,  log_buffer[conn_index][i], LOG_SIZE);
              if(err != 0)
              {
                 LOG_INF(" Flash Write Fails after 3 Retries...");
                 return err;
              }
           }
            LOG_INF("Failed to write log %d: %d", i, err);
           
        }
        else if(err == 0)
        {
           LOG_INF("Writing log %d to 0x%08X Success, first byte: 0x%02X", 
			i, write_addr, log_buffer[i][0]);
            flash_wr_success_count++;
        }

        // Verify
        uint8_t verify_buf[LOG_SIZE] = {0};
        err = flash_read(flash_dev, write_addr, verify_buf, LOG_SIZE);
        if (err || memcmp(log_buffer[i], verify_buf, LOG_SIZE) != 0) {
           // LOG_ERR("Verification failed for log %d at 0x%08X", i, write_addr);
            //return -EIO;
        }
        else
        {
            flash_write_varification_success++;
           //LOG_INF(" Flash Write varification Success");
        }

        k_msleep(1);

    }

    //  Advance pointer & cycle count
    flash_state.flash_logstorage_next_addr += TOTAL_LOG_SIZE;
    flash_state.flash_datalog_write_count++;
  //  flash_state.current_log_index = 0;
      // Reset RAM-only index (volatile)
    // Only now reset buffer and index
    current_log_index_ram[conn_index] = 0;
      epoch_wr_counter_check = 0;

      memset(log_buffer[conn_index], 0, LOGS_PER_WRITE * LOG_SIZE);

    err = flash_params_store();
    if (err) {   
        return err;
    }

   // LOG_INF("Successfully wrote %d logs, next addr: 0x%08X, cycle count: %d",
          // LOGS_PER_WRITE, flash_state.flash_logstorage_next_addr, flash_state.flash_datalog_write_count);

   	 

    // After 5 cycles (50 logs), trigger UART TX
    if (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES) {
        flash_state.flash_datalog_write_count = 0;
        //LOG_INF("Completed %d cycles → scheduling UART transmission", FLASH_MAX_CYCLES);
        uart_start_frame_send = true;
        uart_retry_count = 0;
    }
    

  return 0;
}*/

/*static int flash_write_buffered_logs_for_connection(int conn_index) {
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        LOG_ERR("Invalid conn_index: %d", conn_index);
        return -EINVAL;
    }

    // Check if we have enough logs
    if (epoch_wr_counter_check < LOGS_PER_WRITE) {
        LOG_DBG("Not enough logs to write for slot %d (%d/%d)", 
               conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);
        return 0;
    }

    // *** CRITICAL FIX: Pause scanning during flash write ***
    LOG_INF("======= PAUSING ALL SCANNING FOR FLASH WRITE (SLOT %d) =======", conn_index);
    flash_write_in_progress = true;
    int pause_err = pause_scan();
    if (pause_err != 0 && pause_err != 1) {
        LOG_ERR("Failed to pause scan: %d", pause_err);
        // Continue anyway - flash write is critical
    }

    // Check flash bounds
    if (flash_state.flash_logstorage_next_addr > FLASH_END_ADDR) {
        LOG_WRN("Flash memory reached end for slot %d, erasing...", conn_index);
        erase_flash_pages();
        uart_retry_cnt_for_last_logs = 0;
    }

    LOG_INF("Writing %d logs from slot %d to flash at 0x%08X", 
           LOGS_PER_WRITE, conn_index, flash_state.flash_logstorage_next_addr);

    // Write each log with retry
    for (int i = 0; i < LOGS_PER_WRITE; i++) {
        uint32_t write_addr = flash_state.flash_logstorage_next_addr + (i * LOG_SIZE);

        // Write with 3 retries
        int err = -1;
        for (int retry = 0; retry < 3; retry++) {
            err = flash_write(flash_dev, write_addr, log_buffer[conn_index][i], LOG_SIZE);
            if (err == 0) {
                break;
            }
            LOG_WRN("Flash write retry %d/3 for slot %d, log %d", retry + 1, conn_index, i);
            k_msleep(10);
        }
        
        if (err != 0) {
            LOG_ERR("Flash Write Failed after 3 retries for slot %d, log %d", conn_index, i);
            flash_write_in_progress = false;
            return err;
        }

        LOG_DBG("Wrote log %d to 0x%08X from slot %d (first byte: 0x%02X)", 
               i, write_addr, conn_index, log_buffer[conn_index][i][0]);
        flash_wr_success_count++;

        // Verification
        uint8_t verify_buf[LOG_SIZE] = {0};
        err = flash_read(flash_dev, write_addr, verify_buf, LOG_SIZE);
        if (err == 0 && memcmp(log_buffer[conn_index][i], verify_buf, LOG_SIZE) == 0) {
            flash_write_varification_success++;
        } else {
            LOG_ERR("Flash verification failed for slot %d, log %d", conn_index, i);
        }

        k_msleep(1);
    }

    // Update flash pointers
    flash_state.flash_logstorage_next_addr += TOTAL_LOG_SIZE;
    flash_state.flash_datalog_write_count++;
    
    // Reset the buffer for this slot after successful write
    current_log_index_ram[conn_index] = 0;
    epoch_wr_counter_check = 0;
    memset(log_buffer[conn_index], 0, LOGS_PER_WRITE * LOG_SIZE);

    // Store parameters
    err = flash_params_store();
    if (err) {
        LOG_ERR("Failed to store flash params: %d", err);
        flash_write_in_progress = false;
        return err;
    }

    LOG_INF(" Successfully wrote %d logs from slot %d, next addr: 0x%08X, cycle: %d",
           LOGS_PER_WRITE, conn_index, flash_state.flash_logstorage_next_addr, 
           flash_state.flash_datalog_write_count);

    // *** CRITICAL FIX: Resume scanning after flash write completes ***
    flash_write_in_progress = false;
    LOG_INF("======= RESUMING SCANNING AFTER FLASH WRITE =======");
    int resume_err = resume_scan();
    if (resume_err != 0) {
        LOG_ERR("Failed to resume scan after flash write: %d", resume_err);
        // Schedule retry
        k_work_reschedule(&scan_resume_work, K_MSEC(500));
    }

    // Check UART transmission trigger
    if (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES) {
        flash_state.flash_datalog_write_count = 0;
        uart_start_frame_send = true;
        uart_retry_count = 0;
    }

    return 0;
}*/

static int flash_write_buffered_logs_for_connection(int conn_index) 
{
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        LOG_ERR("Invalid conn_index: %d", conn_index);
        return -EINVAL;
    }

    if (epoch_wr_counter_check < LOGS_PER_WRITE) {
        LOG_DBG("Not enough logs for slot %d (%d/%d)", 
               conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);
        return 0;
    }

    // ★★★ CRITICAL SECTION START ★★★
    LOG_INF("\n");
    LOG_INF("════════════════════════════════════════════════");
    LOG_INF("  CRITICAL FLASH WRITE STARTING (SLOT %d)", conn_index);
    LOG_INF("════════════════════════════════════════════════");
    LOG_INF("\n");
    
    // Set ALL busy flags
    flash_write_in_progress = true;
    flash_operation_active = true;
    system_busy = true;
    
    // Force pause scanning
    pause_scan();
    
    // Small delay to ensure scan fully stopped
    k_msleep(50);

    // Check flash bounds
    if (flash_state.flash_logstorage_next_addr > FLASH_END_ADDR) {
        LOG_WRN("Flash full, erasing...");
        erase_flash_pages();
        uart_retry_cnt_for_last_logs = 0;
    }

    LOG_INF("Writing %d logs from slot %d to 0x%08X", 
           LOGS_PER_WRITE, conn_index, flash_state.flash_logstorage_next_addr);

    // Write each log with retry
    for (int i = 0; i < LOGS_PER_WRITE; i++) {
        uint32_t write_addr = flash_state.flash_logstorage_next_addr + (i * LOG_SIZE);

        int err = -1;
        for (int retry = 0; retry < 3; retry++) {
            err = flash_write(flash_dev, write_addr, log_buffer[conn_index][i], LOG_SIZE);
            if (err == 0) break;
            
            LOG_WRN("Flash write retry %d/3 for slot %d, log %d", retry + 1, conn_index, i);
            k_msleep(10);
        }
        
        if (err != 0) {
            LOG_ERR("Flash Write Failed after retries (slot %d, log %d)", conn_index, i);
            goto flash_write_cleanup;
        }

        flash_wr_success_count++;

        // Verification
        uint8_t verify_buf[LOG_SIZE] = {0};
        err = flash_read(flash_dev, write_addr, verify_buf, LOG_SIZE);
        if (err == 0 && memcmp(log_buffer[conn_index][i], verify_buf, LOG_SIZE) == 0) {
            flash_write_varification_success++;
        } else {
            LOG_ERR("Flash verification failed (slot %d, log %d)", conn_index, i);
        }

        k_msleep(1);
    }

    // Update pointers
    flash_state.flash_logstorage_next_addr += TOTAL_LOG_SIZE;
    flash_state.flash_datalog_write_count++;
    
    // Reset buffer
    current_log_index_ram[conn_index] = 0;
    epoch_wr_counter_check = 0;
    memset(log_buffer[conn_index], 0, LOGS_PER_WRITE * LOG_SIZE);

    // Store parameters
    int err = flash_params_store();
    if (err) {
        LOG_ERR("Failed to store flash params: %d", err);
    }

    LOG_INF("✓ Flash write complete: next=0x%08X, read=0x%08X, cycle=%d",
           flash_state.flash_logstorage_next_addr, 
           flash_state.flashlog_read_addr,
           flash_state.flash_datalog_write_count);
    LOG_INF("\n");

flash_write_cleanup:
    // ★★★ CRITICAL SECTION END ★★★
    flash_write_in_progress = false;
    flash_operation_active = false;
    
    // Check if UART is active before resuming scan
    if (!uart_operation_active) {
        system_busy = false;
        int resume_err = resume_scan();
        if (resume_err != 0) {
            LOG_ERR("Failed to resume scan: %d", resume_err);
            k_work_reschedule(&scan_resume_work, K_MSEC(500));
        }
    }
    
    LOG_INF("════════════════════════════════════════════════");

    // Check UART transmission trigger
    if (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES) {
        flash_state.flash_datalog_write_count = 0;
        uart_start_frame_send = true;
        uart_retry_count = 0;
    }

    return 0;
}


static void process_complete_data_for_connection(int conn_index, const uint8_t *data, size_t len) {
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        LOG_ERR("Invalid conn_index: %d", conn_index);
        return;
    }

    // *** FIX #1: Check buffer BEFORE storing new log ***
    if (current_log_index_ram[conn_index] >= LOGS_PER_WRITE) {
        LOG_INF("*** Buffer full for conn %d! Must write to flash BEFORE accepting new log ***", conn_index);
        
        if (flash_write_in_progress) {
            LOG_WRN("Flash write already in progress, queueing slot %d", conn_index);
            pending_flash_slot = conn_index;
            return;
        }
        
        // *** FIX #2: Disconnect BEFORE flash write to stop data flow ***
        if (conn_pool[conn_index]) {
            LOG_WRN("Disconnecting slot %d to prevent data during flash write", conn_index);
            bt_conn_disconnect(conn_pool[conn_index], BT_HCI_ERR_REMOTE_USER_TERM_CONN);
            k_msleep(50);  // Give time for disconnect to process
        }
        
        flash_write_buffered_logs_for_connection(conn_index);
        
        // Now we have space for the current log - store it
        if(data[0] == CMP_VALID_DATA_BYTE) {
            memcpy(log_buffer[conn_index][current_log_index_ram[conn_index]], 
                  data, len);
            current_log_index_ram[conn_index]++;
            LOG_INF("Stored log %d/%d for connection %d (after flash write)", 
                   current_log_index_ram[conn_index], LOGS_PER_WRITE, conn_index);
        }
        return;
    }

    // *** FIX #3: Normal case - store log if we have space ***
    if (current_log_index_ram[conn_index] < LOGS_PER_WRITE) {
        if(data[0] == CMP_VALID_DATA_BYTE) {
            memcpy(log_buffer[conn_index][current_log_index_ram[conn_index]], 
                  data, len);
            current_log_index_ram[conn_index]++;
            
            LOG_INF("Stored log %d/%d for connection %d", 
                   current_log_index_ram[conn_index], LOGS_PER_WRITE, conn_index);
        } else {
            LOG_WRN("Invalid data byte 0x%02X for slot %d, skipping", data[0], conn_index);
        }
    }
}


void flash_datastorage_check_for_connection(int conn_index)
{
    if (current_log_index_ram[conn_index] >= LOGS_PER_WRITE) {
        LOG_INF("*** BUFFER FULL for connection %d - WRITING %d LOGS TO FLASH ***", 
               conn_index, LOGS_PER_WRITE);
        //flash_write_buffered_logs_for_connection(conn_index);
        flash_write_buffered_logs_for_connection(conn_index);

        //******************* 16 sep 25 added for flash retry ***************************
        if(flash_wr_success_count == 10)
        {
            //LOG_INF("flash_wr_success_count : %d and flash_write_varification_success : %d ",flash_wr_success_count,flash_write_varification_success);
            flash_wr_success_count = 0;
            flash_write_varification_success = 0;
        }
        else
        {
            // Erase 10400 bytes for flash retry
            //flash_erase_for_retry();
            erase_flash_pages();
            // Trigger retry event for Flash write to store datalogs.
            flash_write_buffered_logs_for_connection(conn_index);
        }
        //**********************************************************************************
    }

   // Reset this connection's data
   received_frames[conn_index] = 0;
   memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);
}

void uart_send_buffer(uint8_t *buffer, size_t len) {

	for (size_t i = 0; i < len; i++) {
		uart_poll_out(uart_dev, buffer[i]);
	}
	
 
	 char hex_line[3 * 16 + 1];
	 for (size_t i = 0; i < len; i += 16) {
		 int line_len = 0;
		 size_t chunk_len = (len - i > 16) ? 16 : (len - i);
		 for (size_t j = 0; j < chunk_len; j++) {
			 line_len += snprintf(&hex_line[line_len], sizeof(hex_line) - line_len,
							"%02X ", buffer[i + j]);
		 }
		// LOG_INF("UART Sent: %s", hex_line);
	 }
 }
 
/* Initialize Flash System */
void flash_init(void) {
    flash_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));
    if (!device_is_ready(flash_dev)) {
       // LOG_ERR("Flash device not ready");
        return;
    }
    
   /* LOG_INF("=== Flash Storage System Initialization ===");
    LOG_INF("Flash range: 0x%08X-0x%08X", FLASH_BASE_ADDR, FLASH_END_ADDR);
    LOG_INF("Log size: %d bytes, %d logs per write", LOG_SIZE, LOGS_PER_WRITE);
    LOG_INF("Max cycles before UART send: %d", FLASH_MAX_CYCLES);*/
    
    // Initialize parameters
   // flash_params_init();
    
    // Initialize buffer
    memset(log_buffer, 0, sizeof(log_buffer));
   // current_log_index_ram = 0;
   memset(current_log_index_ram, 0, sizeof(current_log_index_ram));  // CORRECT

   LOG_INF("Flash system ready, current log index: %d", current_log_index_ram[0]);
}
 
 
 /* UART Functions */
 struct uart_data_t {
	 void *fifo_reserved;
	 uint8_t data[UART_BUF_SIZE];
	 uint16_t len;
 };
 
 

 // Single preallocated RX buffer (no malloc, no chaining) 

static void uart_cb_handler(const struct device *dev, struct uart_event *evt, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    static size_t aborted_len;
    static uint8_t *aborted_buf;
    struct uart_data_t *buf;

    switch (evt->type) {
    case UART_RX_RDY: {
        // New bytes are at buf[offset ... offset+len-1] 
        const size_t off = evt->data.rx.offset;
        const size_t add = evt->data.rx.len;
        LOG_INF(" UART DATA LENGTH : %d",add);

        buf = CONTAINER_OF(evt->data.rx.buf, struct uart_data_t, data[0]);
        buf->len = off + add; // total bytes now in rx_a 

         memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
        // Process only the new bytes 
        for (size_t i = 0; i < add; i++) {
            //uint8_t b = evt->data.rx.buf[off + i];
            uart_repsonse_data_varify[i] = evt->data.rx.buf[i];
            //LOG_INF(" UART RESPONSE : %02x",evt->data.rx.buf[i]);
            LOG_INF(" UART RX DATA - Global Buff : %02x",uart_repsonse_data_varify[i]);
             
        }
        
         chk_data_epoch_ack_flag_set();

        break;
    }

    case UART_RX_DISABLED:
        // Should not happen in continuous mode unless error/line ctrl.Re-enable RX defensively on the same buffer. 
        rx_a.len = 0;
        (void)uart_rx_enable(uart_dev, rx_a.data, sizeof(rx_a.data), UART_RX_TIMEOUT);
        break;

    case UART_RX_BUF_REQUEST:
        // Single-buffer mode: ignore (we don't provide chained buffers). 
        break;

    case UART_RX_BUF_RELEASED:
        // Not used without chained buffers. 
        break;

    case UART_TX_DONE: {
        if ((evt->data.tx.len == 0) || (!evt->data.tx.buf)) {
            return;
        }

        if (aborted_buf) {
            buf = CONTAINER_OF(aborted_buf, struct uart_data_t, data[0]);
            aborted_buf = NULL;
            aborted_len = 0;
        } else {
            buf = CONTAINER_OF(evt->data.tx.buf, struct uart_data_t, data[0]);
        }

        // If TX buffers are dynamic elsewhere, free/recycle there. 
        // k_free(buf); 

        buf = k_fifo_get(&fifo_uart_tx_data, K_NO_WAIT);
        if (!buf) {
            return;
        }
        (void)uart_tx(uart_dev, buf->data, buf->len, SYS_FOREVER_MS);
        break;
    }

    case UART_TX_ABORTED: {
        if (!aborted_buf) {
            aborted_buf = (uint8_t *)evt->data.tx.buf;
        }
        aborted_len += evt->data.tx.len;
        buf = CONTAINER_OF(aborted_buf, struct uart_data_t, data[0]);
        (void)uart_tx(uart_dev, &buf->data[aborted_len], buf->len - aborted_len, SYS_FOREVER_MS);
        break;
    }

    default:
        break;
    }
}

static int uart_init(void)
{
    int err;

    if (!device_is_ready(uart_dev)) {
        return -ENODEV;
    }

    rx_a.len = 0;

    err = uart_callback_set(uart_dev, uart_cb_handler, NULL);
    if (err) {
        return err;
    }

    // Start continuous RX on the single preallocated buffer.The timeout defines when you get UART_RX_RDY for partial chunks. 
    return uart_rx_enable(uart_dev, rx_a.data, sizeof(rx_a.data), UART_RX_TIMEOUT);
}

static void scan_filter_match(struct bt_scan_device_info *device_info,
    struct bt_scan_filter_match *filter_match, bool connectable)
{
    char addr[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));

    // Check blacklist first
    if (is_blacklisted(device_info->recv_info->addr)) {
        LOG_DBG("Skipping blacklisted device: %s", addr);
        return;
    }

    // Check if we have available slots BEFORE attempting connection
    if (!is_connection_slot_available()) {
        LOG_WRN("No available connection slots, skipping %s", addr);
        return;
    }

    LOG_INF("\n");
    LOG_INF("Filters matched. Address: %s connectable: %d RSSI: %d",
        addr, connectable, device_info->recv_info->rssi);
}


static void blacklist_cleanup_handler(struct k_work *work)
{
    blacklist_count = 0;
    LOG_INF("Connection blacklist cleared %d", blacklist_count);
}


static void add_to_blacklist(const bt_addr_le_t *addr)
{
    if (blacklist_count < 10) {
        memcpy(&connection_blacklist[blacklist_count], addr, sizeof(bt_addr_le_t));
        blacklist_count++;
        k_work_reschedule(&blacklist_cleanup_work, K_SECONDS(30));
    }
}

static bool is_blacklisted(const bt_addr_le_t *addr)
{
    for (int i = 0; i < blacklist_count; i++) {
        if (bt_addr_le_cmp(addr, &connection_blacklist[i]) == 0) {
            return true;
        }
    }
    return false;
}

static void safe_cleanup_all_connections(void)
{
    LOG_WRN("Force cleaning all connections due to repeated failures - PRESERVING BUFFERED DATA");
    
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (conn_pool[i] != NULL) {
            LOG_INF("Cleaning connection slot %d (preserving %d/%d logs)", 
                   i, current_log_index_ram[i], LOGS_PER_WRITE);
            
            // Cancel any pending work first
            k_work_cancel_delayable(&mtu_exchange_work[i].work);
            
            // Unsubscribe if needed
            if (conn_states[i] == CONN_STATE_SUBSCRIBED) {
                int unsub_err = bt_gatt_unsubscribe(conn_pool[i], &subscribe_params[i]);
                if (unsub_err && unsub_err != -EINVAL) {
                    LOG_DBG("Unsubscribe failed during cleanup: %d", unsub_err);
                }
            }
            
            // Disconnect gracefully
            bt_conn_disconnect(conn_pool[i], BT_HCI_ERR_REMOTE_USER_TERM_CONN);
            
            // Release reference after a short delay to let stack process
            k_msleep(50);
            bt_conn_unref(conn_pool[i]);
            conn_pool[i] = NULL;
            
            // *** CRITICAL: Reset connection state BUT PRESERVE BUFFERED DATA ***
            conn_states[i] = CONN_STATE_FREE;
            received_frames[i] = 0;
            ble_data_ready_flag[i] = false;
            data_non_empty_check[i] = false;
            all_frames_received[i] = false;
            
            // *** PRESERVE: DON'T reset current_log_index_ram[i] ***
            // *** PRESERVE: DON'T clear log_buffer[i] ***
            
            // Only clear temporary frame buffer
            memset(full_data[i], 0, TOTAL_FRAMES * FRAME_SIZE);
            
            // Reset BLE handles
            my_char_handle[i] = 0;
            my_cccd_handle[i] = 0;
            memset(&my_custom_clients[i], 0, sizeof(struct bt_custom_client));
            
            LOG_INF("Force cleaned connection slot %d (still has %d/%d logs)", 
                   i, current_log_index_ram[i], LOGS_PER_WRITE);
        }
    }
    
    // Reset failure counter
    count_t = 0;
    
    // *** NEW: Check if any slots have full buffers that need immediate flash write ***
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (current_log_index_ram[i] >= LOGS_PER_WRITE && !flash_write_in_progress) {
            LOG_WRN("Slot %d has full buffer (%d logs) after cleanup - writing to flash", 
                   i, current_log_index_ram[i]);
            flash_write_buffered_logs_for_connection(i);
        }
    }
}


static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
    static int64_t last_cleanup_time = 0;
    static int recovery_level = 0;
    int64_t now = k_uptime_get();
    
    if (device_info && device_info->recv_info) {
        char addr[BT_ADDR_LE_STR_LEN];
        bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));
        LOG_ERR("Scan connecting failed for %s", addr);
        
        count_t++;
        recovery_level = count_t / 3; // Increase recovery level every 3 failures
        
        LOG_ERR("Connection failure: count=%d, recovery_level=%d", count_t, recovery_level);
        
        // Add to blacklist to avoid immediate retry
        add_to_blacklist(device_info->recv_info->addr);
        
        // Gradual recovery actions based on failure count
        switch (recovery_level) {
            case 1: // 3+ failures - mild cleanup
                if (now - last_cleanup_time > 5000) {
                    safe_cleanup_all_connections();
                    last_cleanup_time = now;
                }
                break;
                
            case 2: // 6+ failures - aggressive cleanup with delay
                if (now - last_cleanup_time > 10000) {
                    safe_cleanup_all_connections();
                    last_cleanup_time = now;
                    k_msleep(2000);
                }
                break;
                
            case 3: // 9+ failures - consider reboot
                if (now - last_cleanup_time > 30000) {
                    LOG_ERR("Persistent connection failures - may need manual intervention");
                    sys_reboot(SYS_REBOOT_COLD);
                }
                break;
                
            default:
                break;
        }
    } else {
        // Reset on success
        count_t = 0;
        recovery_level = 0;
        LOG_INF("Connection recovery state reset");
    }
    
    // Progressive backoff based on failure count
    int backoff_ms = 500 + (recovery_level * 1000);
    k_msleep(backoff_ms);
    
    int err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
    if (err) {
        LOG_ERR("Failed to resume scanning (err %d)", err);
        k_work_reschedule(&scan_resume_work, K_SECONDS(1 + recovery_level));
    } else {
        scan_paused = false;
        LOG_INF("Scanning resumed (recovery_level: %d)", recovery_level);
    }
}



static void scan_connecting(struct bt_scan_device_info *device_info,
    struct bt_conn *conn) {
     default_conn = conn;
     // default_conn = bt_conn_ref(conn);
}
 

 
 /* MTU Exchange */
static void exchange_func(struct bt_conn *conn, uint8_t err, 
                         struct bt_gatt_exchange_params *params) {
    int conn_index = find_connection_index(conn);
    
    if (!err) {
        uint16_t mtu = bt_gatt_get_mtu(conn);
        LOG_INF("Slot %d - Negotiated MTU size: %d", conn_index, mtu);
    } else {
        LOG_WRN("Slot %d - MTU exchange failed (err %" PRIu8 ")", conn_index, err);
    }
}
 
 
 static void write_epoch_time_cb(struct bt_conn *conn, uint8_t err,
	struct bt_gatt_write_params *params) {
	 if (err) {
		// LOG_ERR("Epoch time write failed (err %d)", err);
	 } else {
		 //LOG_INF("Epoch time write successful");
	 }
 }
 
 static void print_current_time_t(struct bt_conn *conn) {

	if (epoch_send_in_progress) {
        return;
    }
    
    epoch_send_in_progress = true;
   // pause_scan();

	 // Get RTC time
	 struct rtc_time current_time;
	 if (rtc_get_time(rtc_dev, &current_time) != 0) {
		// LOG_ERR("Failed to read RTC time");
		 epoch_send_in_progress = false;
		 return;
	 }
 
	 // Convert to Unix epoch 
	 struct tm tm_time = {
		 .tm_year = current_time.tm_year,  // Years since 1900
		 .tm_mon  = current_time.tm_mon,     // 0-11
		 .tm_mday = current_time.tm_mday,
		 .tm_hour = current_time.tm_hour,
		 .tm_min  = current_time.tm_min,
		 .tm_sec  = current_time.tm_sec
	 };
	 time_t epoch_time = mktime(&tm_time);
	 uint32_t epoch_32bit = (uint32_t)epoch_time;
     uint8_t send_epoch_buff[] = {0xAB,  epoch_32bit>> 24, epoch_32bit>> 16, epoch_32bit>> 8, epoch_32bit};
 
	 //LOG_INF("Current epoch time: %lu", epoch_32bit);
     
    
     
 
	 // Send to BLE handle 0x0015 if connection exists
     // Switch from RX to TX mode
/*gpio_pin_set_dt(&rx_en_gpio, 0);      // Disable RX
k_busy_wait(5);                  // Wait a few us (optional, for safe switching)
gpio_pin_set_dt(&tx_en_gpio, 1);      // Enable TX
k_busy_wait(26);*/                 // Wait PA settle time (26 us) before transmitting


	 if (conn) {
		 struct bt_gatt_write_params write_params = {
			 .func    = write_epoch_time_cb,
			 .handle  = 0x0015,
			 .offset  = 0,
			 .data    = &send_epoch_buff,
			 .length  = sizeof(send_epoch_buff),
		 };
 
		 int err = bt_gatt_write(conn, &write_params);
		 if (err) {
			 LOG_ERR("Failed to write epoch time (err %d)", err);
		 } else {
			 LOG_INF("*********************** Sent epoch time to handle 0x0015: %lu **********************", epoch_32bit);
		 }
         print_current_time();
         LOG_INF("\n\n");
	 }

	 epoch_send_in_progress = false;

     /*gpio_pin_set_dt(&tx_en_gpio, 0);
     k_busy_wait(5);
     gpio_pin_set_dt(&rx_en_gpio, 1);
     k_busy_wait(13);*/
     
     // 15 sep 25, added for printing RTC time ************************************
     /*struct rtc_time now;
	 if (rtc_get_time(rtc_dev, &now) == 0) {
		 LOG_INF("Current time: %04d-%02d-%02d %02d:%02d:%02d",
			   now.tm_year, now.tm_mon, now.tm_mday,
			   now.tm_hour, now.tm_min, now.tm_sec);
	 }*/
     //********************************************************************** 

 }

 
static void process_log_handler(struct k_work *work)
{
    //LOG_INF("Processing complete log data in workqueue");

    /* Write logs to flash */
    //process_complete_data(full_data , TOTAL_FRAMES * FRAME_SIZE);

    /* Send epoch time to peripheral (if still connected) */
    if (default_conn) {
        print_current_time_t(default_conn);
    } else {
        //LOG_WRN("No valid connection for epoch send");
    }
}
 

/*static uint8_t custom_uart_notify(struct bt_conn *conn,
	struct bt_gatt_subscribe_params *params,
	const void *data, uint16_t len) {
	char addr[BT_ADDR_LE_STR_LEN];
	static uint8_t frame_checksum = 0;
	static uint32_t total_bytes_received = 0;

    //char addr[BT_ADDR_LE_STR_LEN];
    int conn_index = find_connection_index(conn);


	if (conn) {
		bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	}

	//LOG_DBG("Notification details:");
	//LOG_DBG("- Handle: 0x%04x", params->value_handle);
	//LOG_DBG("- Length: %u bytes", len);

	if (!data) {
		////*LOG_INF("Unsubscribed or notification ended");
		//LOG_INF("Total frames received: %d/%d", received_frames, TOTAL_FRAMES);
		//LOG_INF("Total bytes processed: %u", total_bytes_received);
        received_frames[conn_index] = 0;
		all_frames_received[conn_index] = false;
		frame_checksum = 0;
		return BT_GATT_ITER_CONTINUE;
	}

	if (len != FRAME_SIZE) {
		//LOG_ERR("Invalid frame size: %d (expected %d)", len, FRAME_SIZE);
		return BT_GATT_ITER_CONTINUE;
	}

    if (received_frames[conn_index] >= TOTAL_FRAMES) {
        LOG_WRN("Received extra frame for slot %d (already have %d frames), resetting",
               conn_index, received_frames[conn_index]);
        received_frames[conn_index] = 0;
    }

	uint8_t current_checksum = 0;
	for (int i = 0; i < len; i++) {
		current_checksum += ((const uint8_t *)data)[i];
	}

    memcpy(&full_data[conn_index][received_frames[conn_index] * FRAME_SIZE], data, len);
    received_frames[conn_index]++;
	//total_bytes_received += len;
	frame_checksum += current_checksum;

    LOG_DBG("Frame %d/%d received for connection %d", 
        received_frames[conn_index], TOTAL_FRAMES, conn_index);

	//LOG_INF("Frame %d/%d received (checksum: 0x%02x)", 
		  // received_frames, TOTAL_FRAMES, current_checksum);

	if (received_frames[conn_index] == TOTAL_FRAMES) {
        uint16_t current_packet_counter = ((full_data[conn_index][13] << 8) | full_data[conn_index][14]);  
        uint32_t print_epoch_from_tag = ((full_data[conn_index][15] << 24) | (full_data[conn_index][16] << 16) | (full_data[conn_index][17] << 8) | full_data[conn_index][18]);
        for(int i=1;i<10;i++)
        {
          current_device_name[i-1] =  full_data[i];
        }
        
        LOG_INF("*********************************  Device name : %s PACKET COUNTER : %d and epoch_from_tag : %d ***************************",current_device_name,current_packet_counter,print_epoch_from_tag);     
		
              if(((strstr(current_device_name,previous_device_name)) == 0) && (current_packet_counter == previous_packet_counter))
              //if(current_packet_counter != previous_packet_counter)
              {
                 LOG_INF(" ************** Duplicate packet counter for same device.... ***********");
              } 
              else
              {
                 //process_complete_data(full_data, TOTAL_FRAMES * FRAME_SIZE);  // check flash write for data logging.
                 process_complete_data_for_connection(conn_index, full_data[conn_index], TOTAL_FRAMES * FRAME_SIZE);
                 epoch_wr_counter_check++;
                 
             }
            

              if (epoch_wr_counter_check <= LOGS_PER_WRITE)  // write epoch to the tag only when 10 log buffer is empty for next log.
              {
                 print_current_time_t(conn);    // Write epoch to the tag
                 flash_state.print_scan_device_count++;
              }
                
		        //received_frames = 0;
                memset(&received_frames[conn_index], 0, sizeof(received_frames[conn_index]));
		        total_bytes_received = 0;
		        frame_checksum = 0;
                data_non_empty_check[conn_index] = true;
                memset(&full_data,0,sizeof(full_data));
                previous_packet_counter = current_packet_counter;
                memset(&previous_device_name,0,sizeof(previous_device_name));
                memcpy(&previous_device_name,current_device_name,10);
                memset(&current_device_name,0,sizeof(current_device_name));
                
         //datalog_cnt_for_device++;
       //  if((datalog_cnt_for_device <= 10) && (full_data[0] == CMP_VALID_DATA_BYTE))
        // {
         //  memcpy(&ble_temp_data_buffer[ble_temp_data_buffer_idx], full_data, CHUNK_SIZE);
          // ble_temp_data_buffer_idx+=CHUNK_SIZE;   
             
         // print_current_time_t(conn);    // Write epoch to the tag
		 // received_frames = 0;
		  //total_bytes_received = 0;
		 // frame_checksum = 0;
//data_non_empty_check = true;
        //}
	}

	return BT_GATT_ITER_CONTINUE;
}*/


static uint8_t custom_uart_notify(struct bt_conn *conn,
    struct bt_gatt_subscribe_params *params,
    const void *data, uint16_t len) {
    char addr[BT_ADDR_LE_STR_LEN];
    static uint8_t frame_checksum = 0;
    static uint32_t total_bytes_received = 0;

    if (uart_operation_active || flash_operation_active) {
        LOG_WRN("Dropping BLE data during critical operation");
        return BT_GATT_ITER_CONTINUE;
    }

    int conn_index = find_connection_index(conn);
    if (conn_index < 0) {
        LOG_ERR("Notification for unknown connection");
        return BT_GATT_ITER_STOP;
    }

    if (conn) {
        bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
    }

    if (!data) {
        received_frames[conn_index] = 0;
        all_frames_received[conn_index] = false;
        frame_checksum = 0;
        return BT_GATT_ITER_CONTINUE;
    }

    if (len != FRAME_SIZE) {
        return BT_GATT_ITER_CONTINUE;
    }

    if (received_frames[conn_index] >= TOTAL_FRAMES) {
        LOG_WRN("Received extra frame for slot %d (already have %d frames), resetting",
               conn_index, received_frames[conn_index]);
        received_frames[conn_index] = 0;
    }

    uint8_t current_checksum = 0;
    for (int i = 0; i < len; i++) {
        current_checksum += ((const uint8_t *)data)[i];
    }

    memcpy(&full_data[conn_index][received_frames[conn_index] * FRAME_SIZE], data, len);
    received_frames[conn_index]++;
    frame_checksum += current_checksum;

    LOG_DBG("Frame %d/%d received for connection %d", 
        received_frames[conn_index], TOTAL_FRAMES, conn_index);

    if (received_frames[conn_index] == TOTAL_FRAMES) {
        // *** CRITICAL FIX: Check if flash write is in progress ***
        if (flash_write_in_progress) {
            LOG_WRN("Flash write in progress, buffering data for slot %d", conn_index);
            // Data is already in full_data[conn_index], will be processed later
            ble_data_ready_flag[conn_index] = true;
            return BT_GATT_ITER_CONTINUE;
        }

        uint16_t current_packet_counter = ((full_data[conn_index][13] << 8) | full_data[conn_index][14]);  
        uint32_t print_epoch_from_tag = ((full_data[conn_index][15] << 24) | (full_data[conn_index][16] << 16) | (full_data[conn_index][17] << 8) | full_data[conn_index][18]);
        
        for(int i=1; i<10; i++) {
            current_device_name[i-1] = full_data[conn_index][i];
        }
        
        LOG_INF("*********************************  Device name : %s PACKET COUNTER : %d and epoch_from_tag : %d ***************************",
               current_device_name, current_packet_counter, print_epoch_from_tag);     
        
        if(((strstr(current_device_name, previous_device_name)) == 0) && (current_packet_counter == previous_packet_counter)) {
            LOG_INF(" ************** Duplicate packet counter for same device.... ***********");
        } else {
            process_complete_data_for_connection(conn_index, full_data[conn_index], TOTAL_FRAMES * FRAME_SIZE);
            epoch_wr_counter_check++;
        }

        if (epoch_wr_counter_check <= LOGS_PER_WRITE) {
            print_current_time_t(conn);
            flash_state.print_scan_device_count++;
        }
                
        received_frames[conn_index] = 0;
        total_bytes_received = 0;
        frame_checksum = 0;
        data_non_empty_check[conn_index] = true;
        memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);
        previous_packet_counter = current_packet_counter;
        memset(&previous_device_name, 0, sizeof(previous_device_name));
        memcpy(&previous_device_name, current_device_name, 10);
        memset(&current_device_name, 0, sizeof(current_device_name));
    }

    return BT_GATT_ITER_CONTINUE;
}



static int bt_custom_subscribe_receive(struct bt_custom_client *custom)
{
    int conn_index = find_connection_index(custom->conn);
   /* if (conn_index < 0) {
        LOG_ERR("Subscribe for unknown connection");
        return -EINVAL;
    }
*/
    if (!custom || !custom->conn || !custom->value_handle || !custom->cccd_handle) {
        LOG_ERR("Invalid custom client parameters for slot %d", conn_index);
        return -EINVAL;
    }

    //static struct bt_gatt_subscribe_params subscribe_params[MAX_CONNECTIONS];  it is globally decleared already
    
    memset(&subscribe_params[conn_index], 0, sizeof(subscribe_params[conn_index]));
    subscribe_params[conn_index].value_handle = custom->value_handle;
    subscribe_params[conn_index].ccc_handle = custom->cccd_handle;
    subscribe_params[conn_index].notify = custom_uart_notify;
    subscribe_params[conn_index].value = BT_GATT_CCC_NOTIFY;
    
    int err = bt_gatt_subscribe(custom->conn, &subscribe_params[conn_index]);
    if (err) {
        LOG_ERR("Subscription failed for slot %d: %d", conn_index, err);
        return err;
    }

    LOG_INF("Subscribed for slot %d (value handle: 0x%04x)", 
           conn_index, custom->value_handle);
    return 0;
}
 
static uint8_t discover_func(struct bt_conn *conn,
    const struct bt_gatt_attr *attr,
    struct bt_gatt_discover_params *params)
{
    /*LOG_INF("=== HEAP STATUS - DISCOVERY START ===");
    LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
           total_allocated, total_freed, total_allocated - total_freed);*/

    int conn_index = find_connection_index(conn);
    if (conn_index < 0) {
        LOG_ERR("Discovery for unknown connection");
        return BT_GATT_ITER_STOP;
    }

    int err;
    
    if (!attr) {
        LOG_INF("Discovery complete for slot %d", conn_index);

        // Assign discovered handles to connection-specific client structure
        my_custom_clients[conn_index].conn = conn;
        my_custom_clients[conn_index].value_handle = my_char_handle[conn_index];
        my_custom_clients[conn_index].cccd_handle = my_cccd_handle[conn_index];

        if (bt_custom_subscribe_receive(&my_custom_clients[conn_index])) {
            LOG_INF("Subscription failed for slot %d", conn_index);
        } else {
            conn_states[conn_index] = CONN_STATE_SUBSCRIBED;
            LOG_INF("Successfully subscribed for slot %d", conn_index);
        }

        return BT_GATT_ITER_STOP;
    }

    if (params->type == BT_GATT_DISCOVER_PRIMARY) {
        struct bt_gatt_service_val *svc = (struct bt_gatt_service_val *)attr->user_data;

        // Use per-connection discover_params
        discover_params[conn_index].uuid = NULL;
        discover_params[conn_index].start_handle = attr->handle + 1;
        discover_params[conn_index].end_handle = svc->end_handle;
        discover_params[conn_index].type = BT_GATT_DISCOVER_CHARACTERISTIC;
        discover_params[conn_index].func = discover_func;

        err = bt_gatt_discover(conn, &discover_params[conn_index]);
        if (err) {
            LOG_INF("Characteristic discovery failed for slot %d (err %d)", conn_index, err);
        }
        return BT_GATT_ITER_STOP;

    } else if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
        struct bt_gatt_chrc *chrc = (struct bt_gatt_chrc *)attr->user_data;
        my_char_handle[conn_index] = chrc->value_handle;

        discover_params[conn_index].uuid = BT_UUID_GATT_CCC;
        discover_params[conn_index].start_handle = my_char_handle[conn_index] + 1;
        discover_params[conn_index].end_handle = params->end_handle;
        discover_params[conn_index].type = BT_GATT_DISCOVER_DESCRIPTOR;
        discover_params[conn_index].func = discover_func;

        err = bt_gatt_discover(conn, &discover_params[conn_index]);
        if (err) {
            LOG_INF("Descriptor discovery failed for slot %d (err %d)", conn_index, err);
        }
        return BT_GATT_ITER_STOP;

    } else if (params->type == BT_GATT_DISCOVER_DESCRIPTOR) {
        if (bt_uuid_cmp(attr->uuid, BT_UUID_GATT_CCC) == 0) {
            my_cccd_handle[conn_index] = attr->handle;
            LOG_INF("CCCD handle for slot %d: 0x%04x", conn_index, my_cccd_handle[conn_index]);
        }
    }

    /*LOG_INF("=== HEAP STATUS - DISCOVERY END ===");
    LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
           total_allocated, total_freed, total_allocated - total_freed);*/

    return BT_GATT_ITER_CONTINUE;
}
 
static int start_discovery(struct bt_conn *conn, int conn_index) {
    int err;
    
    //LOG_INF("Starting discovery for custom UUID, slot %d", conn_index);
    char uuid_str[37];
    bt_uuid_to_str(&custom_uart_uuid.uuid, uuid_str, sizeof(uuid_str));
    LOG_INF("Custom UUID: %s", uuid_str);

    // Initialize fresh discover_params for this connection
    memset(&discover_params[conn_index], 0, sizeof(discover_params[conn_index]));
    discover_params[conn_index].uuid = &custom_uart_uuid.uuid;
    discover_params[conn_index].func = discover_func;
    discover_params[conn_index].start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
    discover_params[conn_index].end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
    discover_params[conn_index].type = BT_GATT_DISCOVER_PRIMARY;

    // Reset handles for this connection
    my_char_handle[conn_index] = 0;
    my_cccd_handle[conn_index] = 0;

    err = bt_gatt_discover(conn, &discover_params[conn_index]);
    if (err) {
        LOG_ERR("Custom service discovery failed for slot %d (err %d)", conn_index, err);
        return err;
    }
    
    LOG_INF("Discovery started successfully for slot %d", conn_index);
    return 0;
}
 
 /* NUS Client Implementation */
 static uint8_t nus_client_cb(struct bt_nus_client *nus, const uint8_t *data, uint16_t len) {
	 //LOG_INF("Received %u bytes from NUS", len);
	// printk("Received %u bytes from NUS", len);
	 return 0;
 }
 
 static int nus_client_init(void) {
	 struct bt_nus_client_init_param init = {
		 .cb = {
			 .received = nus_client_cb,
		 }
	 };
	 return bt_nus_client_init(&nus_client, &init);
 }


 /* Connection Callbacks */
 BT_CONN_CB_DEFINE(conn_callbacks) = {
	 .connected = on_connected,
	 .disconnected = on_disconnected,
	 .security_changed = on_security_changed
 };

  struct bt_gatt_dm_cb discovery_cb = {
	 .completed         = discovery_complete,
	 .service_not_found = discovery_service_not_found,
	 .error_found       = discovery_error,
 };
 
 
 void on_security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err) {
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
 
	 if (err) {
		 //LOG_ERR("Security failed: %s (level %d, err %d)", addr, level, err);
	 } else {
		// /LOG_INF("Security changed: %s (level %d)", addr, level);
		 //printk("Security changed: %s (level %d)", addr, level);
	 }

	  err = bt_gatt_dm_start(conn,
					BT_UUID_NUS_SERVICE,
					&discovery_cb,
					&nus_client);
	 if (err) {
		/*LOG_INF("could not start the discovery procedure, error "
			 "code: %d", err);*/
	 }
	 else{
		/*LOG_INF("service discovery started");
		 LOG_INF("start the discovery procedure, error "
			 "code: %d", err);*/
	 }
 }
 

 // Then modify your on_connected and scan_connecting_error functions:
 
 /*void on_connected(struct bt_conn *conn, uint8_t err) {
    //print_current_time();
    scan_paused = true; 
    memset(&full_data,0,sizeof(full_data));
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
     int conn_index = find_connection_index(conn);
	 if (err) {
		// /*LOG_INF("Failed to connect to %s, 0x%02x %s\n", addr, err,
			// bt_hci_err_to_str(err));
             LOG_INF("Conn fail err code: %d",err);

	//  CRITICAL FIX: Clean up failed connection attempt
    if (conn_connecting == conn) {
        conn_connecting = NULL;  // Free the slot for new attempts
    }
 
		 const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);
		 if (addr_ptr && bt_addr_le_cmp(addr_ptr, &last_connected_addr) == 0) {
			 connection_attempts++;
		 } else {
			 bt_addr_le_copy(&last_connected_addr, addr_ptr);
			 connection_attempts = 1;
		 }
 
		 if (connection_attempts >= MAX_CONNECTION_ATTEMPTS) {
			// /*LOG_WRN("Max connection attempts (%d) reached for %s - giving up",
					//MAX_CONNECTION_ATTEMPTS, addr);
			 connection_attempts = 0;
			 k_sleep(K_MSEC(5000)); // Wait longer before retrying
		 }
 
		 k_sleep(K_MSEC(1000));
		 int scan_err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
		 if (scan_err) {
			 //LOG_ERR("Scanning failed to start (err %d)", scan_err);
		 }
     
      k_work_reschedule(&scan_resume_work, K_MSEC(500));
      return;
  }

  
     ble_comm_check_flag = true;
	 // Connection successful - reset counter
	 connection_attempts = 0;
	 count = 0;
	 memset(globalupper, 0, sizeof(globalupper));
	 globalupper_index = 0;
 
	 //LOG_INF("Connected: %s", addr);
 
	// /*static struct bt_gatt_exchange_params exchange_params;
	 //exchange_params.func = exchange_func;
	// err = bt_gatt_exchange_mtu(conn, &exchange_params);
	// if (err) {
		 //LOG_WRN("MTU exchange failed (err %d)", err);
	// }

      // /* original safe code follows... 
    conn_pool[conn_index] = bt_conn_ref(conn);
    // conn_pool[conn_index] = conn; 
     conn_states[conn_index] = CONN_STATE_CONNECTED;
     conn_addresses[conn_index] = *bt_conn_get_dst(conn);
     connection_start_time[conn_index] = k_uptime_get();
     //  Clear connecting pointer
     if (conn_connecting == conn) {
         conn_connecting = NULL;
     }
 
     received_frames[conn_index] = 0;
     memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);
     all_frames_received[conn_index] = false;
     ble_data_ready_flag[conn_index] = false;
     data_non_empty_check[conn_index] = false;
 
     LOG_INF("Connected: %s -> Slot %d (buffer has %d/%d logs)",
            addr, conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);
 
    // /* start MTU exchange as you already do... 
     memset(&exchange_params[conn_index], 0, sizeof(exchange_params[conn_index]));
     exchange_params[conn_index].func = exchange_func;
     k_work_reschedule(&mtu_exchange_work[conn_index].work, K_MSEC(100));
 
     ///*LOG_INF("=== HEAP STATUS - CONNECT END ===");
    // LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
           // total_allocated, total_freed, total_allocated - total_freed);
 
 
	// start_discovery(conn);
 }
*/

void on_connected(struct bt_conn *conn, uint8_t err) {
    scan_paused = true; 
    char addr[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));


    if (uart_operation_active || flash_operation_active) {
        LOG_WRN("Rejecting connection during critical operation (UART=%d, Flash=%d)",
               uart_operation_active, flash_operation_active);
        bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        return;
    }
    
    
    if (err) {
        LOG_INF("Conn fail err code: %d", err);

        if (conn_connecting == conn) {
            conn_connecting = NULL;
        }

        const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);
        if (addr_ptr && bt_addr_le_cmp(addr_ptr, &last_connected_addr) == 0) {
            connection_attempts++;
        } else {
            bt_addr_le_copy(&last_connected_addr, addr_ptr);
            connection_attempts = 1;
        }

        if (connection_attempts >= MAX_CONNECTION_ATTEMPTS) {
            connection_attempts = 0;
            k_sleep(K_MSEC(5000));
        }

        k_sleep(K_MSEC(1000));
        int scan_err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
        if (scan_err) {
            //LOG_ERR("Scanning failed to start");
        }
        k_work_reschedule(&scan_resume_work, K_MSEC(500));
        return;
    }

    ble_comm_check_flag = true;
    connection_attempts = 0;
    count = 0;
    memset(globalupper, 0, sizeof(globalupper));
    globalupper_index = 0;

    // Find free slot
    int conn_index = find_free_connection_slot();
    if (conn_index < 0) {
        LOG_ERR("No free connection slot available for %s - disconnecting", addr);
        bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
        k_work_reschedule(&scan_resume_work, K_MSEC(100));
        return;
    }

    // Assign connection to slot
    conn_pool[conn_index] = bt_conn_ref(conn);
    conn_states[conn_index] = CONN_STATE_CONNECTED;
    conn_addresses[conn_index] = *bt_conn_get_dst(conn);
    connection_start_time[conn_index] = k_uptime_get();
    
    if (conn_connecting == conn) {
        conn_connecting = NULL;
    }

    //  CRITICAL: Only clear frame buffer, NOT the log buffer
    received_frames[conn_index] = 0;
    memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);
    all_frames_received[conn_index] = false;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;

    //  DON'T reset current_log_index_ram[conn_index]
    //  DON'T clear log_buffer[conn_index]
    // The new device will continue adding to existing logs

    LOG_INF("Connected: %s -> Slot %d (continuing with %d/%d logs already buffered)",
           addr, conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);

    // Start MTU exchange
    memset(&exchange_params[conn_index], 0, sizeof(exchange_params[conn_index]));
    exchange_params[conn_index].func = exchange_func;
    k_work_reschedule(&mtu_exchange_work[conn_index].work, K_MSEC(100));
}

  // Delayed MTU exchange per connection
  static void delayed_mtu_exchange_handler(struct k_work *work)
  {
     /*LOG_INF("=== HEAP STATUS - MTU EXCHANGE START ===");
     LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
            total_allocated, total_freed, total_allocated - total_freed);*/
 
      // Get the k_work_delayable from the work pointer
      struct k_work_delayable *dwork = k_work_delayable_from_work(work);
      
      // Find which connection this work belongs to
      int conn_index = -1;
      for (int i = 0; i < MAX_CONNECTIONS; i++) {
          if (dwork == &mtu_exchange_work[i].work) {
              conn_index = i;
              break;
          }
      }
      
      if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
          LOG_ERR("Invalid connection index in MTU exchange handler");
          return;
      }
      
      if (!conn_pool[conn_index] || conn_states[conn_index] != CONN_STATE_CONNECTED) {
          LOG_WRN("Connection slot %d not available for MTU exchange", conn_index);
          return;
      }
      
      int err = bt_gatt_exchange_mtu(conn_pool[conn_index], &exchange_params[conn_index]);
      if (err) {
          if (err == -EALREADY) {
              LOG_DBG("MTU already exchanged for slot %d", conn_index);
          } else {
              LOG_WRN("MTU exchange failed for slot %d (err %d) - using default", conn_index, err);
          }
      }
 
      /*LOG_INF("=== HEAP STATUS - MTU EXCHANGE END ===");
     LOG_INF("Allocated: %zu, Freed: %zu, Current: %zu", 
            total_allocated, total_freed, total_allocated - total_freed);*/
 
      LOG_INF("********************STARTING DISCOVER FOR SLOT %d*******************",conn_index);
      // Always proceed to discovery, even on failure
      start_discovery(conn_pool[conn_index], conn_index);
  }

 
 /*static void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    char addr_str[BT_ADDR_LE_STR_LEN];  // Renamed to avoid conflict
    bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));

    //LOG_INF("Disconnected: %s (reason 0x%02x)\n", addr_str, reason);

    int conn_index = find_connection_index(conn);
    if (conn_index >= 0) {
        LOG_INF("Disconnected: %s (slot %d, reason 0x%02x)", addr_str, conn_index, reason);
        
        //  Release the reference WE took in on_connected
        if (conn_pool[conn_index]) {
            bt_conn_unref(conn_pool[conn_index]);
            conn_pool[conn_index] = NULL;
            LOG_INF("Released reference for slot %d", conn_index);
        }
        
        // Cancel any pending MTU exchange work for this connection
        k_work_cancel_delayable(&mtu_exchange_work[conn_index].work);

    // DIRECT CLEANUP HERE - don't call cleanup_connection
    if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED) {
        int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
        if (unsub_err && unsub_err != -EINVAL) {
            // Log if needed
        }
    }

    // Clear connection state
    conn_states[conn_index] = CONN_STATE_FREE;
    received_frames[conn_index] = 0;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;
    all_frames_received[conn_index] = false;

           // current_log_index_ram[conn_index] = 0;

        // Clear buffers
        memset(log_buffer[conn_index], 0, LOGS_PER_WRITE * LOG_SIZE);
        memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);

        // Reset BLE handles
        my_char_handle[conn_index] = 0;
        my_cccd_handle[conn_index] = 0;
        memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));
        
        LOG_INF("Connection slot %d cleaned up in on_disconnected", conn_index);
    }
    if (default_conn != conn) {
        return;
    }
    
    // Store the last connected address
    const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);  // Renamed
    if (addr_ptr) {
        bt_addr_le_copy(&last_connected_addr, addr_ptr);
    }
    
   // bt_conn_unref(default_conn);
    //default_conn = NULL;

   // ble_data_ready_flag = true;
    k_work_reschedule(&scan_resume_work, K_MSEC(100));
   
}*/


// ====================================================================================
// SOLUTION: Preserve partial logs in slots across connections
// ====================================================================================

// ====================================================================================
// STEP 1: Update cleanup_connection() - DON'T reset buffer or index
// ====================================================================================
/*static void cleanup_connection(int conn_index)
{
    if (conn_index < 0 || conn_index >= MAX_CONNECTIONS) {
        return;
    }

    LOG_INF("Cleaning up connection slot %d (preserving %d/%d logs)", 
           conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);

    // Unsubscribe if subscribed
    if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED && conn_pool[conn_index]) {
        int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
        if (unsub_err && unsub_err != -EINVAL) {
            LOG_DBG("Unsubscribe failed for slot %d: %d", conn_index, unsub_err);
        }
    }

    // Cancel pending work
    k_work_cancel_delayable(&mtu_exchange_work[conn_index].work);

    // Release connection reference
    if (conn_pool[conn_index]) {
        bt_conn_unref(conn_pool[conn_index]);
        conn_pool[conn_index] = NULL;
    }

    // Clear connection state BUT KEEP THE BUFFER
    conn_states[conn_index] = CONN_STATE_FREE;
    received_frames[conn_index] = 0;
    ble_data_ready_flag[conn_index] = false;
    data_non_empty_check[conn_index] = false;
    all_frames_received[conn_index] = false;
    
    //  CRITICAL CHANGE: DON'T reset current_log_index_ram[conn_index]
    //  CRITICAL CHANGE: DON'T clear log_buffer[conn_index]
    // This preserves partial logs for the next device that uses this slot
    
    // Only clear temporary frame buffer
    memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);

    // Reset BLE handles
    my_char_handle[conn_index] = 0;
    my_cccd_handle[conn_index] = 0;
    memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));

    LOG_INF("Connection slot %d freed (still has %d/%d logs buffered)", 
           conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);
}*/

// ====================================================================================
// STEP 2: Update on_disconnected() - DON'T reset buffer
// ====================================================================================
static void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));

    int conn_index = find_connection_index(conn);
    if (conn_index >= 0) {
        LOG_INF("Disconnected: %s (slot %d, reason 0x%02x, preserving %d logs)", 
               addr_str, conn_index, reason, current_log_index_ram[conn_index]);
        
        // Unsubscribe BEFORE releasing reference
        if (conn_states[conn_index] == CONN_STATE_SUBSCRIBED && conn_pool[conn_index]) {
            int unsub_err = bt_gatt_unsubscribe(conn_pool[conn_index], &subscribe_params[conn_index]);
            if (unsub_err && unsub_err != -EINVAL) {
                LOG_DBG("Unsubscribe failed for slot %d: %d", conn_index, unsub_err);
            }
        }
        
        // Cancel pending work
        k_work_cancel_delayable(&mtu_exchange_work[conn_index].work);

        // Release connection reference
        if (conn_pool[conn_index]) {
            bt_conn_unref(conn_pool[conn_index]);
            conn_pool[conn_index] = NULL;
        }

        // Clear connection state BUT preserve buffer
        conn_states[conn_index] = CONN_STATE_FREE;
        received_frames[conn_index] = 0;
        ble_data_ready_flag[conn_index] = false;
        data_non_empty_check[conn_index] = false;
        all_frames_received[conn_index] = false;

        // KEEP: current_log_index_ram[conn_index] - Don't reset!
        // KEEP: log_buffer[conn_index] - Don't clear!
        
        // Only clear temporary buffers
        memset(full_data[conn_index], 0, TOTAL_FRAMES * FRAME_SIZE);

        // Reset BLE handles
        my_char_handle[conn_index] = 0;
        my_cccd_handle[conn_index] = 0;
        memset(&my_custom_clients[conn_index], 0, sizeof(struct bt_custom_client));
        
        LOG_INF("Slot %d freed with %d/%d logs preserved for next connection", 
               conn_index, current_log_index_ram[conn_index], LOGS_PER_WRITE);
    }
    
    if (default_conn != conn) {
        return;
    }
    
    // Store last connected address
    const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);
    if (addr_ptr) {
        bt_addr_le_copy(&last_connected_addr, addr_ptr);
    }
    
    k_work_reschedule(&scan_resume_work, K_MSEC(100));
}

 static void discovery_complete(struct bt_gatt_dm *dm, void *context)
 {

    // Switch to TX mode before sending
  /*  gpio_pin_set_dt(&rx_en_gpio, 0);
    k_busy_wait(5);
    gpio_pin_set_dt(&tx_en_gpio, 1);
    k_busy_wait(26);*/

	 /*LOG_INF("Service discovery completed");
	 LOG_INF("Service discovery completed, now need to discover characteristic");*/
	 bt_gatt_dm_data_print(dm);
 
	 struct bt_conn *conn = bt_gatt_dm_conn_get(dm);
	 ARG_UNUSED(conn);
	 //start_discovery(conn);
 
	 bt_gatt_dm_data_release(dm);

     /*gpio_pin_set_dt(&tx_en_gpio, 0);
     k_busy_wait(5);
     gpio_pin_set_dt(&rx_en_gpio, 1);
     k_busy_wait(13);*/

 }
 
 
 static void discovery_service_not_found(struct bt_conn *conn, void *context) {
	 //LOG_ERR("Service not found");
 }
 
 static void discovery_error(struct bt_conn *conn, int err, void *context) {
	// LOG_ERR("Discovery error: %d", err);
 }


 static struct bt_conn_auth_cb conn_auth_callbacks = {
	.cancel = auth_cancel,
};

static struct bt_conn_auth_info_cb conn_auth_info_callbacks = {
	.pairing_complete = pairing_complete,
	.pairing_failed = pairing_failed
};


 static void auth_cancel(struct bt_conn *conn) {
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	 //LOG_INF("Pairing cancelled: %s", addr);
 }
 
 static void pairing_complete(struct bt_conn *conn, bool bonded) {
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	 LOG_INF("Pairing completed: %s, bonded: %d", addr, bonded);
 }
 
 static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason) {
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	 /*LOG_WRN("Pairing failed conn: %s, reason %d %s", addr, reason,
		bt_security_err_to_str(reason));*/
 }
 

 BT_SCAN_CB_INIT(scan_cb, scan_filter_match, NULL,
    scan_connecting_error, scan_connecting);

    static int scan_init(void) {
		int err;
		struct bt_scan_init_param scan_init = {
			.connect_if_match = 1,
		};
	
		bt_scan_init(&scan_init);
		bt_scan_cb_register(&scan_cb);
	
		err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_NUS_SERVICE);
		if (err) {
			//LOG_ERR("Scanning filters cannot be set (err %d)", err);
			return err;
		}
	
		err = bt_scan_filter_enable(BT_SCAN_UUID_FILTER, false);
		if (err) {
			//LOG_ERR("Filters cannot be turned on (err %d)", err);
			return err;
		}
		//LOG_INF("Scan module initialized");
		return err;
    }
    
	void print_ble_mac_address(void)
	{
		bt_addr_le_t addr;
		size_t count = 1;
		char addr_str[BT_ADDR_LE_STR_LEN];
	
		bt_id_get(&addr, &count);
		bt_addr_le_to_str(&addr, addr_str, sizeof(addr_str));
		LOG_INF("Device BLE MAC address: %s", addr_str);
		//printk("Device BLE MAC address: %s\n", addr_str);
	}

    // SUVARNA 4th NOV 2025, Added for handling UART last datalog retry (10 times)
    void check_datalog_in_flash_before_overwrite()
    {
        if((flash_state.flash_logstorage_next_addr == 0x0007E640) || (flash_state.flash_logstorage_next_addr == 0x00071B20))
            {
               //if((uart_retry_cnt_for_last_logs < UART_RETRY_FOR_LAST_LOGS) && (flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr))
               if(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)
                {
                  uart_send_start_frame();
                  uart_retry_cnt_for_last_logs++;
                   uart_response_timer_start();
                }
                else{
                    //send_uart_data_completion_ack();
                    resume_scan(); 
                }
            }
            else {
                 //send_uart_data_completion_ack();
                 resume_scan();
               
            }
    }

    void check_uart_retry_tmr_to_start()
    {
        uint32_t logs_written = (flash_state.flash_logstorage_next_addr - flash_state.flashlog_read_addr) / LOG_SIZE;
    
        if (!uart_retry_timer_started && (logs_written % UART_SEND_DATALOGS == 0) && (logs_written != 0))
        {
            app_uart_retry_timer_start();
            // LOG_INF(" UART RETRY TMR starts.....");
        }
        else if (!uart_retry_timer_started && (logs_written < UART_SEND_DATALOGS))
        {
            resume_scan();
        }
    }
    


void set_rtc_cal_from_stm32_epoch()
{
    received_epoch = (uart_repsonse_data_varify[5] << 24) | 
                                     (uart_repsonse_data_varify[6] << 16) | 
                                     (uart_repsonse_data_varify[7] << 8) | 
                                     uart_repsonse_data_varify[8];
    get_rtc_cal_epoch_fwrire();
    uint32_t epoch_diff_calculated = received_epoch - flash_state.rtc_calender_epoch;

    LOG_INF("Epoch from STM32 is : %d AND EPOCH DIFF IS : %d",received_epoch,epoch_diff_calculated);
    if((received_epoch >= flash_state.rtc_calender_epoch ) && (epoch_diff_calculated <= COMP_EPOCH_DIFF_WITH_STM))
    {
        LOG_INF("Setting RTC CAL from STM32 Epoch with difference : %d",(flash_state.rtc_calender_epoch - received_epoch));
         // Set RTC from received epoch
        set_rtc_from_epoch(received_epoch);
        flash_params_store();
              
    }
}


void send_uart_data_completion_ack()
{

}

/*static void handle_uart_single_log_ack(void)
{

    if (!uart_operation_active) {
        LOG_WRN("Single log ACK received but UART not active - ignoring");
        uart_single_log_ack_flag = false;
        memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
        return;
    }

    uart_single_log_ack_flag = false;
    uart_response_timer_stop();
    
    if ((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && 
        (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && 
        (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && 
        (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3])) {
        
        // Update read pointer
        flash_state.flashlog_read_addr += (UART_SEND_DATALOGS * LOG_SIZE);
        flash_state.printf_uart_send_datalaog_cnt += UART_SEND_DATALOGS; 
        flash_params_store();
        
        LOG_INF("✓ UART sent 10 logs, read_addr=0x%08X, total=%d",
               flash_state.flashlog_read_addr, 
               flash_state.printf_uart_send_datalaog_cnt);

        // Set RTC
        set_rtc_cal_from_stm32_epoch();
        
        // Check if more data
        if (flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr) {
            LOG_INF("More data available, continuing...");
            uart_send_start_frame();
            uart_response_timer_start();
        } else { 
            LOG_INF("✓ UART transmission complete");
            memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
            k_mutex_lock(&operation_mutex, K_FOREVER);
            uart_operation_active = false;
            if (!flash_operation_active) {
                system_busy = false;
                resume_scan();
            }
        }  
    } else {
        // ACK mismatch - end UART session
        LOG_WRN("UART ACK mismatch, ending session");
        uart_operation_active = false;
        
        if (!flash_operation_active) {
            system_busy = false;
            check_uart_retry_tmr_to_start();
        }
    }
}*/


static void handle_uart_single_log_ack(void)
{
    // ★★★ SAFETY CHECK: Verify UART is actually active ★★★
    if (!uart_operation_active) {
        LOG_WRN("Single log ACK received but UART not active - ignoring");
        uart_single_log_ack_flag = false;
        memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
        return;
    }

    uart_single_log_ack_flag = false;
    uart_response_timer_stop();
    
    if ((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && 
        (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && 
        (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && 
        (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3])) {
        
        // Update read pointer
        flash_state.flashlog_read_addr += (UART_SEND_DATALOGS * LOG_SIZE);
        flash_state.printf_uart_send_datalaog_cnt += UART_SEND_DATALOGS; 
        flash_params_store();
        
        LOG_INF("✓ UART sent 10 logs, read_addr=0x%08X, total=%d",
               flash_state.flashlog_read_addr, 
               flash_state.printf_uart_send_datalaog_cnt);

        // Set RTC
        set_rtc_cal_from_stm32_epoch();
        
        // Check if more data to send
        if (flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr) {
            LOG_INF("More data available, continuing UART transmission...");
            memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
            uart_send_start_frame();
            uart_response_timer_start();
        } else { 
            // ★★★ UART COMPLETE - Clear ALL flags and buffers ★★★
            LOG_INF("✓ UART transmission complete - all data sent");
            
            // Clear ALL UART-related flags and buffers
            memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
            memset(&uart_singlelog_ack_chk, 0, sizeof(uart_singlelog_ack_chk));
            uart_datalogs_send_ack_flag = false;
            uart_single_log_ack_flag = false;
            uart_busy_flag = false;
            set_uart_garbage_response_flag = false;
            
            k_mutex_lock(&operation_mutex, K_FOREVER);
            uart_operation_active = false;
            
            if (!flash_operation_active) {
                system_busy = false;
                scan_paused = false;
                k_mutex_unlock(&operation_mutex);
                
                int err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
                if (err != 0) {
                    LOG_ERR("Failed to resume scan: %d", err);
                    k_work_reschedule(&scan_resume_work, K_MSEC(500));
                } else {
                    LOG_INF("✓ Scan resumed after UART completion");
                }
            } else {
                k_mutex_unlock(&operation_mutex);
                LOG_DBG("Scan resume deferred - flash operation active");
            }
        }  
    } else {
        // ACK mismatch - end UART session
        LOG_WRN("UART ACK mismatch, ending session");
        
        // Clear ALL UART-related state
        memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
        uart_datalogs_send_ack_flag = false;
        
        k_mutex_lock(&operation_mutex, K_FOREVER);
        uart_operation_active = false;
        
        if (!flash_operation_active) {
            system_busy = false;
            scan_paused = false;
            k_mutex_unlock(&operation_mutex);
            
            check_uart_retry_tmr_to_start();
        } else {
            k_mutex_unlock(&operation_mutex);
        }
    }
}



static void handle_uart_busy(void)
{
    uart_busy_flag = false;
    uart_response_timer_stop();
    
    LOG_INF("STM32 busy, will retry later");
    
    // End UART session
    uart_operation_active = false;
    
    if (!flash_operation_active) {
        system_busy = false;
        check_uart_retry_tmr_to_start();
    }
}

static void handle_uart_timeout(void)
{
    uart_response_timeout_flag = false;
    uart_res_tmr_started_flag = false;
    
    LOG_WRN("UART response timeout");
    
    // End UART session
    uart_operation_active = false;
    
    if (!flash_operation_active) {
        system_busy = false;
        check_uart_retry_tmr_to_start();
    }
}

static void handle_uart_garbage(void)
{
    set_uart_garbage_response_flag = false;
    memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
    uart_response_timer_stop();
    
    LOG_WRN("UART garbage response received");
    
    // End UART session
    uart_operation_active = false;
    
    if (!flash_operation_active) {
        system_busy = false;
        check_uart_retry_tmr_to_start();
    }
}



int main(void)
{
    int err;

    LOG_INF("\n\n\n\n---------------------------------- CODE RESET/STARTED --------------------------------------");
    LOG_INF("################## &&&&&&&&&&&&&&&& #################### &&&&&&&&&&&&&&&&&&&");
    
    err = bt_conn_auth_cb_register(&conn_auth_callbacks);
    if (err) {
        return 0;
    }

    err = bt_conn_auth_info_cb_register(&conn_auth_info_callbacks);
    if (err) {
        return 0;
    }

    err = bt_enable(NULL);
    if (err) {
        return 0;
    }
    LOG_INF("Bluetooth initialized for device 3 with UART 10 logs...");

    LOG_INF("Multilink system initialized with %d maximum connections", MAX_CONNECTIONS);

    // Initialize work items for each connection
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        k_work_init_delayable(&mtu_exchange_work[i], delayed_mtu_exchange_handler);
        work_conn_map[i] = i;
    }

    if (IS_ENABLED(CONFIG_SETTINGS)) {
        settings_load();
    }

    init_rtc_calender();
    flash_init();
    read_flash_params();
    
    uart_init();

    // Initialize WDT 
    err = wdt_init();
    if (err) {
        LOG_ERR("WDT initialization failed: %d", err);
    }

    err = scan_init();
    if (err != 0) {
        LOG_ERR("scan_init failed (err %d)", err);
        return 0;
    }

    err = nus_client_init();
    if (err != 0) {
        LOG_ERR("nus_client_init failed (err %d)", err);
        return 0;
    }

    print_ble_mac_address();
    app_timers_init();

    err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
	  LOG_INF("Scanning successfully started Initially with err code : %d",err);
    
      
     check_uart_retry_tmr_to_start();
     if(uart_retry_timer_started == true)
     {
        pause_scan();
     }

    // =============================================================================
    // MAIN LOOP WITH FLASH WRITE PROTECTION
    // =============================================================================
    for (;;) {
        // Feed watchdog regularly
        feed_watchdog();

        if (pending_flash_slot >= 0 && !flash_write_in_progress && !uart_operation_active) {
            LOG_INF("Processing pending flash write for slot %d", pending_flash_slot);
            int slot = pending_flash_slot;
            pending_flash_slot = -1;
            flash_write_buffered_logs_for_connection(slot);
        }

        // *** MODIFIED: Process ready flags with flash write protection ***
        // Process pending flash writes (only if UART not active)
    if (pending_flash_slot >= 0 && !flash_write_in_progress && !uart_operation_active) {
        LOG_INF("Processing pending flash write for slot %d", pending_flash_slot);
        int slot = pending_flash_slot;
        pending_flash_slot = -1;
        flash_write_buffered_logs_for_connection(slot);
    }

    // Process ready flags (only if system not busy)
    if (!system_busy) {
        for (int i = 0; i < MAX_CONNECTIONS; i++) {
            if (ble_data_ready_flag[i]) {
                if (flash_write_in_progress || uart_operation_active) {
                    continue;  // Defer processing
                }

                ble_data_ready_flag[i] = false;
                
                if (data_non_empty_check[i]) {
                    data_non_empty_check[i] = false;
                    flash_datastorage_check_for_connection(i);
                    
                    uint16_t print_packet_count = ((full_data[i][13] << 8) | full_data[i][14]);  
                    LOG_INF("Device: %c%c%c%c%c%c%c%c%c, Packet: %d",
                           full_data[i][1], full_data[i][2], full_data[i][3], 
                           full_data[i][4], full_data[i][5], full_data[i][6],
                           full_data[i][7], full_data[i][8], full_data[i][9],
                           print_packet_count);
                    
                    process_complete_data_for_connection(i, full_data[i], 
                                                        TOTAL_FRAMES * FRAME_SIZE);
                }
                
                received_frames[i] = 0;
                all_frames_received[i] = false;
            }
        }
    }
        // Handle UART data transmission when flash cycles complete
        handle_uart_start_frame_send();

        // UART data logs send ACK handling
        if (uart_datalogs_send_ack_flag && uart_operation_active) {
            uart_datalogs_send_ack_flag = false; 
            
            int stm32_tid_cntr = ((uart_repsonse_data_varify[4] << 24) | 
                                 (uart_repsonse_data_varify[5] << 16) | 
                                 (uart_repsonse_data_varify[6] << 8) | 
                                 uart_repsonse_data_varify[7]);
       
            LOG_INF("TID from STM32: %d", stm32_tid_cntr);
            
            // ★★★ FIX 2: Only continue if this is first ACK with valid TID ★★★
            if (stm32_tid_cntr != 0) {
                uart_response_timer_stop();
                memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
                
                // Send actual data logs
                uart_send_stored_logs();
                
                // Wait for single log ACK (not data ACK)
                uart_response_timer_start();
            } else {
                // TID=0 means garbage - ignore it
                LOG_DBG("Ignoring TID=0 response");
                uart_datalogs_send_ack_flag = false;
                memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
            }
        }
        // In your UART single log ACK handler:
/*if(uart_single_log_ack_flag == true) {
    uart_single_log_ack_flag = false;
    uart_response_timer_stop();
    pause_scan();
    
    if((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && 
       (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && 
       (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && 
       (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3])) {
        
        // SIMPLE: Update read_addr ONLY when UART actually sends data
        flash_state.flashlog_read_addr = flash_state.flashlog_read_addr + (UART_SEND_DATALOGS * LOG_SIZE);
        flash_state.printf_uart_send_datalaog_cnt = flash_state.printf_uart_send_datalaog_cnt + UART_SEND_DATALOGS; 
        flash_params_store();
        
        LOG_INF("UART: Sent 10 logs successfully");
        LOG_INF("  READ_ADDR advanced to: 0x%08X", flash_state.flashlog_read_addr);
        LOG_INF("  TOTAL_LOGS_SENT: %d", flash_state.printf_uart_send_datalaog_cnt);

        // Set RTC from STM32 epoch
        set_rtc_cal_from_stm32_epoch();
        
        // Check if more data to send
        if(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr) {
            uart_send_start_frame();
            uart_response_timer_start();
            LOG_INF("More data available - sending next batch");
        } else { 
            check_uart_retry_tmr_to_start();
            LOG_INF("All data sent - resuming normal operation");
        }  
    } else {
        check_uart_retry_tmr_to_start();
    }
}*/

if (uart_single_log_ack_flag && uart_operation_active) {
    handle_uart_single_log_ack();
}

 // ★★★ FIX 4: Clear flag if UART not active ★★★
 if (uart_single_log_ack_flag && !uart_operation_active) {
    uart_single_log_ack_flag = false;
    memset(&uart_repsonse_data_varify, 0, sizeof(uart_repsonse_data_varify));
    LOG_DBG("Cleared stale uart_single_log_ack_flag");
}

if (uart_busy_flag) {
    handle_uart_busy();
}

if (uart_response_timeout_flag) {
    handle_uart_timeout();
}

if (set_uart_garbage_response_flag) {
    handle_uart_garbage();
}

        // System reset check
        check_system_reset();

        k_sleep(K_MSEC(100));
    }
}
 


 // nrf21540 documentation link : https://docs.nordicsemi.com/bundle/ncs-3.1.0/page/nrfxlib/mpsl/README.html#mpsl
 // ****************last updated code : 17th NOV 2025, 3:30 PM  ********************


 // Multilink Part Added on (17-11-12) 6:00 PM



// Update or set RTC calender to the current time always before flashing code to scanner.
// Need to Test Flash erase API (will it erases 0x0007E000 whole page?)



/**********************************************************************************************
1) Mutlilink 10 log should be stored propeerly in the flash.
2) Uart data send properly. 

 **********************************************************************************************/
