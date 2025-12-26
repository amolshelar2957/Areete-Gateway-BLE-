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
 #include <zephyr/drivers/spi.h>
 
 



 
 //#define SYSTEM_RESET_INTERVAL_MS (5U * 60U * 1000U) /* 5 minutes */
#define SYSTEM_RESET_INTERVAL_MS (24U * 60U * 60U * 1000U) /* 24 h */
#define SYSTEM_RESET_CHECK_INTERVAL_MS 60000 /* check every minute */

static int64_t boot_time_ms;
static int64_t last_check_ms;
static int counter_scan;

static uint8_t hard_fault_counter;

__attribute__((section(".noinit")))
volatile uint32_t hardfault_counter_check;

uint32_t hardfault_ram_backup = 0;


 #define MAX_CONNECTION_ATTEMPTS 3
static int connection_attempts = 0;
static bt_addr_le_t last_connected_addr;
 
uint32_t app_epoch = 1766487462;
uint32_t Hardfault_reg;

 #define DEVICE_NAME_MAX_LEN 32
 
 LOG_MODULE_REGISTER(combined_ble, LOG_LEVEL_INF);
 
 /* Hardware Configuration */
 #define LED_PIN 17
 #define BLINK_INTERVAL_MS 5000
 #define GPIO0_NODE DT_NODELABEL(gpio0)
 #define UART_DEVICE_NODE DT_NODELABEL(uart0)
 #define WDT_FEED_INTERVAL_MS 2000
#define WDT_TIMEOUT_MS 5*60000    //7*60000



static const struct device *wdt_dev;
static int wdt_channel_id;



// Add this function prototype at the top (before handle_uart_epoch_reception)
static int set_rtc_from_epoch(uint32_t epoch_time);


#define UART_RETRY_ATTEMPTS 3          // 3 retry attempts as requested
#define UART_RETRY_INTERVAL_MS 60000    // 1 second between retries (adjust as needed)
#define FLASH_MAX_CYCLE_COUNT 1000     // Your maximum flash cycle count
 
/* Flash Configuration */
#define FLASH_BASE_ADDR        0x00065000
#define FLASH_ERASE_SIZE       0x17000   //0x1A000
#define FLASH_END_ADDR         0x0007BDA0    //0x0007E000
#define FLASH_PARAM_ADDR       0x0007F000  // For storing pointers
#define FLASH_PAGE_SIZE        4096
#define LOG_SIZE               1040
#define LOGS_PER_WRITE         3 //10        // Number of logs to buffer before flash write
#define TOTAL_LOG_SIZE         (LOG_SIZE * LOGS_PER_WRITE)
#define FLASH_MAX_CYCLES       10   //5   //1        // Number of write cycles before sending via UART
#define CMP_VALID_DATA_BYTE 0xC1
#define RTC_TICK_CNT_CHECK 60
#define UPADTE_PERIODIC_FLASH_PARAMS_CNT 20
#define UART_SEND_DATALOGS 30    //50  //10          // Number of logs sent through UART
#define SCAN_RESUME_CHK_1 0xD1
#define SCAN_RESUME_CHK_2 0x01
#define INITIAL_EPOCH_SET_BYTE_1 0xE1
#define INITIAL_EPOCH_SET_BYTE_2 0x01


 
 /* BLE Configuration */
 #define UART_BUF_SIZE 20
 #define NUS_WRITE_TIMEOUT K_MSEC(150)
 #define UART_WAIT_FOR_BUF_DELAY K_MSEC(50)
 //#define UART_RX_TIMEOUT 5000000
 #define UART_RX_TIMEOUT 200
 

 /* Data Transmission */
 #define TOTAL_FRAMES 26
 #define FRAME_SIZE 40
 #define TOTAL_DATA_SIZE 10400
 #define CHUNK_SIZE 1040
 #define NUM_CHUNKS (TOTAL_DATA_SIZE / CHUNK_SIZE)
 #define SEND_INTERVAL_MS (5 * 60 * 1000)  // 5 minutes
 

 #define BT_UUID_CUSTOM_UART_VAL \
	 BT_UUID_128_ENCODE(0x5d501457, 0x1baf, 0x4b06, 0xbf37, 0x58ae4fe51e0f)
 
 #define ZEPHYR_USER_NODE DT_PATH(zephyr_user)
 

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
#define COMP_EPOCH_DIFF_WITH_STM 180    //1800 
#define RTC_CAL_SET_DIFF_CHK 30

#define SCAN_START_CMD1
#define SCAN_START_CMD12
#define SCAN_STOP_CMD1
#define SCAN_STOP_CMD2
  



//  GPIO's ASSIGNMENT for configuration
#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec xtal_1 =
        GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, xtal_2_gpios);
static const struct gpio_dt_spec xtal_2 =
        GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, xtal_2_gpios);


static const struct gpio_dt_spec rst =
        GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, rst_gpios);

static const struct gpio_dt_spec nfc1 =
        GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, nfc1_gpios);

static const struct gpio_dt_spec nfc2 =
        GPIO_DT_SPEC_GET(ZEPHYR_USER_NODE, nfc2_gpios);




 /* Custom UART Service UUID */
 static struct bt_uuid_128 custom_uart_uuid = BT_UUID_INIT_128(
	 0x0F, 0x1E, 0xE5, 0x4F, 0xAE, 0x58, 0x37, 0xBF,
	 0x06, 0x4B, 0xAF, 0x1B, 0x57, 0x14, 0x50, 0x5D
 );
 



// struct defines 
static struct flash_params flash_state;
static const struct device *flash_dev;
static struct uart_data_t rx_a;   /* single RX buffer */
struct bt_hci_vs_static_addr *addrs;


 static const struct device *uart_dev = DEVICE_DT_GET(UART_DEVICE_NODE);
 static const struct device *rtc_dev = DEVICE_DT_GET_ANY(zephyr_rtc_emul);
 static struct bt_conn *default_conn;
 static struct bt_nus_client nus_client;
 static K_FIFO_DEFINE(fifo_uart_rx_data);
 static K_FIFO_DEFINE(fifo_uart_tx_data);


// Global Bool FLAGS
volatile bool uart_busy_flag = false;
volatile bool uart_datalogs_send_ack_flag = false;
volatile bool data_non_empty_check = false;
volatile bool check_uart_txdata_flag = false;
volatile bool set_uart_garbage_response_flag = false;
volatile bool uart_single_log_ack_flag = false;
volatile bool set_periodic_flash_params_update_flag = false;
volatile bool scan_start_flag_check = false;
volatile bool epoch_set_flag_from_stm = false;

volatile bool uart_tx_flag = false;
volatile bool uart_start_frame_send = false;
volatile bool scan_paused = false;
volatile bool ble_data_ready_flag = false;
volatile bool ble_comm_check_flag = false;
volatile bool check_uart_flash_evt_before_rst = false;
volatile bool scanner_uart_active_flag = false;



// GLobal Variables and buffers
static uint8_t log_buffer[LOGS_PER_WRITE][LOG_SIZE];
static uint8_t current_log_index_ram = 0;
uint8_t rtc_tick_cycle_per_minute = 0;
uint8_t uart_retry_cnt_for_last_logs = 0;
uint32_t received_epoch = 0;
uint32_t update_epoch_manually = 0;
uint32_t rst_check_counter = 0;
uint32_t hardfault_flash_counter = 0;
uint8_t uart_repsonse_data_varify[20] = {0};
uint8_t uart_singlelog_ack_chk[5] = {0};
uint8_t count= 0;
static char addr_str[BT_ADDR_STR_LEN];
int addr_count;
uint32_t scan_start_chk_counter = 0;

uint32_t stm32_tid_cntr = 0;
uint32_t stm_log_stored_cnt = 0;
uint32_t stm32_initial_time = 0;
uint8_t stm32_rst_reson = 0;
static int uart_retry_count = 0;
uint32_t reas = 0;

uint32_t read_flash_buff[7] = {0};
uint32_t flash_wr_params[7] = {0};
int err = 0;
uint32_t required_space = TOTAL_LOG_SIZE;
uint8_t flash_write_varification_success = 0;
uint8_t flash_wr_success_count = 0;
uint32_t rtc_tick_cnt = 0;



 /* Custom UART Client */
 static struct bt_gatt_discover_params discover_params;
 static uint16_t my_char_handle = 0;
 static uint16_t my_cccd_handle = 0;
 
 struct bt_custom_client {
	 struct bt_conn *conn;
	 uint16_t value_handle;
	 uint16_t cccd_handle;
 };

 static struct bt_custom_client my_custom_client;




// Modify your flash_params structure
struct flash_params {
    uint32_t flash_logstorage_next_addr;
    uint32_t flashlog_read_addr;
    uint32_t  flash_datalog_write_count;
    uint32_t rtc_calender_epoch;
    uint32_t print_scan_device_count;
    uint32_t printf_uart_send_datalaog_cnt;
    uint32_t rst_check_for_store;
};



 /* Data Buffers */
 static uint8_t full_data[TOTAL_FRAMES * FRAME_SIZE];
 static uint8_t ble_temp_data_buffer[TOTAL_DATA_SIZE] = {0};
 int ble_temp_data_buffer_idx = 0;
 uint8_t datalog_cnt_for_device = 0;
 static size_t received_frames = 0;
 static uint8_t uart_data[TOTAL_DATA_SIZE];
 static int current_chunk = 0;
 uint32_t previous_packet_counter = 0;
 uint8_t current_device_name[10] = {0};
 uint8_t previous_device_name[10] = {0};
 uint8_t epoch_wr_counter_check = 0;



/* Function declarations */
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
static void send_epoch_ack_to_tag(struct bt_conn *conn);
static int flash_params_store(void);
static uint8_t uart_send_start_frame(void);
static void uart_send_stored_logs(void);
static int get_rtc_cal_epoch_fwrire();
static int read_flash_params(void);
static void check_system_reset(void);
static void system_reset_handler(void);
static void check_system_reset(void);
static int flash_datastorage_check();


void chk_data_epoch_ack_flag_set();
void set_rtc_cal_from_stm32_epoch();
void set_rtc_cal_from_stm_initial();
void check_uart_retry_tmr_to_start();
void print_ble_mac_address(void);
static void log_reset_reason(void);





//************************************************************************ */
// hardfault handler

void k_sys_fatal_error_handler(unsigned int reason, const z_arch_esf_t *esf)
{
    hardfault_counter_check = rst_check_counter;
    hardfault_flash_counter = rst_check_counter;
    LOG_INF("k_sys_fatal_error_handler  = 0x%x",rst_check_counter);

    unsigned int key = irq_lock(); // Disable interrupts

    flash_params_store(); // Your function to save data to flash

    irq_unlock(key); // Re-enable interrupts (optional, as reset will re-enable anyway)

    LOG_INF("Hard fault loop occur");

    sys_reboot(SYS_REBOOT_COLD); // Reset the system
}

//******************************************************************************** */




//********************************* k timer Function Definitions ********************************************** 
/* Timer objects */
static struct k_timer uart_retry_timer;
static struct k_timer reset_timer;
static struct k_timer uart_res_timeout_timer;



#define ONE_DAY_TIMER_CNT 144   // k timer start for 10 min, hence 10*6 = 60 minute, total= 6*24=144=1 day count
#define RESET_DAY_COUNT 1
#define RESET_DEVICE_CNT (ONE_DAY_TIMER_CNT * RESET_DAY_COUNT)

// Expiry/stop handlers 
static void uart_retry_timer_timeout(struct k_timer *timer_id);
static void uart_retry_timer_stopped(struct k_timer *timer_id);
static void reset_timer_timeout(struct k_timer *timer_id);
static void reset_timer_stopped(struct k_timer *timer_id);
static void uart_resp_timeout_handle(struct k_timer *timer_id); 
static void uart_resp_timeout_stop(struct k_timer *timer_id);


volatile bool uart_retry_timer_started = false;
volatile bool device_reset_flag_chk = false;
volatile bool uart_response_timeout_flag = false;
volatile bool uart_res_tmr_started_flag = false;
int reset_timer_count_chk = 0;




// UART RETRY TIMER TIMEOUT ANS STOP HANDLER
static void uart_retry_timer_timeout(struct k_timer *timer_id) 
{ 
    rst_check_counter = 0x11000011;
    uart_start_frame_send = true;
    uart_retry_timer_started = false;
    LOG_INF("UART Retry timer timeout");
    rst_check_counter = 0x11000022;
}

static void uart_retry_timer_stopped(struct k_timer *timer_id)
{
    
}



// UART RESET TIMER TIMEOUT AND STO HANDLER
static void reset_timer_timeout(struct k_timer *timer_id)  
{
    rst_check_counter = 0x11000033;
    device_reset_flag_chk = true;
}   

static void reset_timer_stopped(struct k_timer *timer_id)  
{

}   


// UART RESPONSE TIMER TIMEOUT AND STOP HANDLER
static void uart_resp_timeout_handle(struct k_timer *timer_id) 
{ 
    rst_check_counter = 0x11000044;
    uart_response_timeout_flag = true;
    LOG_INF(" UART resp. timer timeout");
}

static void uart_resp_timeout_stop(struct k_timer *timer_id)
{
   rst_check_counter = 0x11000055;
  LOG_INF(" UART response timer stopped before timeout...");
}


// INITIALISE ALL K TIMERS
void app_timers_init(void)
{
    // Initialize both timers with their handlers 
    k_timer_init(&uart_retry_timer, uart_retry_timer_timeout, uart_retry_timer_stopped);
    k_timer_init(&reset_timer,      reset_timer_timeout,      reset_timer_stopped);
    k_timer_init(&uart_res_timeout_timer,      uart_resp_timeout_handle,      uart_resp_timeout_stop); 
}


// START AND STOP UART RETRY TIMER
void app_uart_retry_timer_start(void)
{
     rst_check_counter = 0x11000066;
    // Fire once after 1 minute 
    k_timer_start(&uart_retry_timer, K_MINUTES(1), K_NO_WAIT);
    uart_retry_timer_started = true;
    LOG_INF(" UART Retry TMR started...");
}

void app_uart_retry_timer_stop(void)
{
     rst_check_counter = 0x11000077;
    k_timer_stop(&uart_retry_timer);
}


// START AND STOP UART RESET TIMER
void app_reset_timer_start(void)
{
     rst_check_counter = 0x11000088;
    k_timer_start(&reset_timer, K_MINUTES(1), K_NO_WAIT);  // 1 day = 24 hours, hence 7*24 = 168 hours
    LOG_INF(" System Reset timer started with rst_chk_cnt %d",reset_timer_count_chk);
}

void app_reset_timer_stop(void)
{
   rst_check_counter = 0x11000099;
    k_timer_stop(&reset_timer);
}


// START AND STOP UART RESPONSE TIMER
void uart_response_timer_start(void)
{
     rst_check_counter = 0x110000aa;
    k_timer_start(&uart_res_timeout_timer, K_SECONDS(15), K_NO_WAIT);
    uart_res_tmr_started_flag = true;
    scanner_uart_active_flag = true;
    LOG_INF(" UART resp. timer stared...");
}

void uart_response_timer_stop(void)
{
     rst_check_counter = 0x110000bb;
    k_timer_stop(&uart_res_timeout_timer);
   // LOG_INF("uart_response_timer_stopped...");
   uart_res_tmr_started_flag = false;
   
}

 //**************************************************************************** */



static int get_rtc_cal_epoch_fwrire()
{
	 struct rtc_time current_time;
	 if (rtc_get_time(rtc_dev, &current_time) != 0) 
     {
		return 1;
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
     flash_state.rtc_calender_epoch = (uint32_t)epoch_time;
     LOG_INF(" -------------- CURRENT RTC CAL in Scanner : %d  -------------------",flash_state.rtc_calender_epoch);
       
     return 0;

    }




static int read_flash_params(void) 
{   
    memset(&read_flash_buff, 0, sizeof(read_flash_buff));
    err = flash_read(flash_dev, FLASH_PARAM_ADDR, read_flash_buff, sizeof(read_flash_buff));
    if (err) {
        LOG_ERR("Flash read failed during verification: %d", err);
        return err;
    }
    else
    {
        if((read_flash_buff[0] == 0xffffffff) && (read_flash_buff[1] == 0xffffffff) && (read_flash_buff[2] == 0xffffffff))
        {
           // rst_check_counter = 0x11001100;
            // Initialize with defaults
            flash_state.flash_logstorage_next_addr = FLASH_BASE_ADDR;
            flash_state.flashlog_read_addr = FLASH_BASE_ADDR;
            flash_state.flash_datalog_write_count = 0;
            get_rtc_cal_epoch_fwrire();
            flash_state.print_scan_device_count = 0;
            flash_state.printf_uart_send_datalaog_cnt = 0;
            flash_state.rst_check_for_store = rst_check_counter;  // Add this
            
            // Fill flash write param buffer with ALL 7 values
            flash_wr_params[0] = flash_state.flash_logstorage_next_addr;
            flash_wr_params[1] = flash_state.flashlog_read_addr;
            flash_wr_params[2] = flash_state.flash_datalog_write_count;
            flash_wr_params[3] = flash_state.rtc_calender_epoch;
            flash_wr_params[4] = flash_state.print_scan_device_count;
            flash_wr_params[5] = flash_state.printf_uart_send_datalaog_cnt;
            flash_wr_params[6] = flash_state.rst_check_for_store;  // Add this
            
            err = flash_write(flash_dev, FLASH_PARAM_ADDR, flash_wr_params, sizeof(flash_wr_params));
            if (err) 
            {
             // rst_check_counter = 0x11001111;
              LOG_ERR("Failed to write params to flash: %d", err);
              return err;
            }
            
        }
        else
        {
            rst_check_counter = 0x11001133;
            // Read ALL 7 values
            flash_state.flash_logstorage_next_addr = read_flash_buff[0];
            flash_state.flashlog_read_addr = read_flash_buff[1];
            flash_state.flash_datalog_write_count = read_flash_buff[2];
            flash_state.rtc_calender_epoch = read_flash_buff[3];
            flash_state.print_scan_device_count = read_flash_buff[4];
            flash_state.printf_uart_send_datalaog_cnt = read_flash_buff[5];
            flash_state.rst_check_for_store = read_flash_buff[6];  // Add this
            
            Hardfault_reg = read_flash_buff[6];
            // Set RTC from received epoch
            set_rtc_from_epoch(flash_state.rtc_calender_epoch);
            LOG_INF("Parameter values read from flash : flash_write_addr=0x%08X, flash_read_addr=0x%08X, flash_wr_count=%d, rst_check_counter=0x%08X",
                    flash_state.flash_logstorage_next_addr, flash_state.flashlog_read_addr, 
                    flash_state.flash_datalog_write_count, flash_state.rst_check_for_store); 
        }
    }  
    return 0;
}



static void system_reset_handler(void) {
    LOG_INF("System reset requested, storing flash parameters");
     rst_check_counter = 0x11001199;
    // Store current parameters before reset
    int err = flash_params_store();
    if (err) {
         rst_check_counter = 0x110011aa;
        //LOG_ERR("Failed to store flash params before reset: %d", err);
    } else {
         rst_check_counter = 0x110011bb;
       // LOG_INF("Flash parameters stored successfully before reset");
    }
    
    k_sleep(K_MSEC(100));
    sys_reboot(SYS_REBOOT_COLD);
}


static void check_system_reset(void)
{
       int64_t now = k_uptime_get();
       if ((now - last_check_ms) < SYSTEM_RESET_CHECK_INTERVAL_MS) 
       {
          rst_check_counter = 0x110011cc;
          return;
       }
    
       last_check_ms = now;

        if ((now - boot_time_ms) >= SYSTEM_RESET_INTERVAL_MS) 
        {      
          LOG_INF("check_system_reset....IN ");
          rst_check_counter = 0x1155;

          rst_check_counter = 0x110011dd;
          LOG_INF("EXECUTING PERIODIC SYSTEM RESET....");
          pause_scan();
          rst_check_counter = 0x1166;

          LOG_INF("////////////////////////=======================CRITICAL SECTION =====================/////////////////");
          LOG_INF("check_uart_flash_evt_before_rst: %d", check_uart_flash_evt_before_rst);
          LOG_INF("current_log_index_ram: %d", current_log_index_ram);
          LOG_INF("uart_retry_timer_started: %d", uart_retry_timer_started);
          LOG_INF("scanner_uart_active_flag: %d", scanner_uart_active_flag);
          LOG_INF("Flash write addr: 0x%08X", flash_state.flash_logstorage_next_addr);
          LOG_INF("Flash read addr: 0x%08X", flash_state.flashlog_read_addr);

          system_reset_handler();
          LOG_INF("check_system_reset....OUT");
        }
}



/* WDT event handler */
static void wdt_handler(const struct device *wdt_dev, int channel_id)
{
    rst_check_counter = 0x110011ee;
    LOG_ERR("Watchdog timeout! System will reset.");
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

    
    err = wdt_setup(wdt_dev, WDT_OPT_PAUSE_IN_SLEEP);
    // ADDED ON 9th DEC 2025, for WDT timer RUN only when CPU runs.
    //err = wdt_setup(wdt_dev, WDT_OPT_PAUSE_IN_SLEEP | WDT_OPT_PAUSE_HALTED_BY_DBG);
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
   /*get_rtc_cal_epoch_fwrire();
    LOG_INF(" ========== rst_check_counter = 0x%x and scan_start_chk_counter : 0x%x ==========",rst_check_counter,scan_start_chk_counter);
    LOG_INF("======= Hardfault_ram_backup = %x  Hardfault_flash_backup = %x ,  Reset Reason = %08x ==========",hardfault_ram_backup, Hardfault_reg,reas);
   */
   err = wdt_feed(wdt_dev, wdt_channel_id);
   LOG_INF(" ----------------------------- WDT FEED ERR CDOE : %d  ----------------------------------",err);

}



void chk_data_epoch_ack_flag_set()
{
    if((uart_repsonse_data_varify[0] == UART_DATASEND_ACK_BYTE_1) && (uart_repsonse_data_varify[1] == UART_DATASEND_ACK_BYTE_2) && (uart_repsonse_data_varify[2] == UART_DATASEND_ACK_BYTE_3) && (uart_repsonse_data_varify[3] == UART_DATASEND_ACK))
    {
        rst_check_counter = 0x11002211;
        // ACK
        uart_datalogs_send_ack_flag = true;
    }
    else if((uart_repsonse_data_varify[0] == UART_DATASEND_ACK_BYTE_1) && (uart_repsonse_data_varify[1] == UART_DATASEND_ACK_BYTE_2) && (uart_repsonse_data_varify[2] == UART_DATASEND_ACK_BYTE_3) && (uart_repsonse_data_varify[3] == UART_DATASEND_NACK))
    {
        rst_check_counter = 0x11002222;
        // NACK
        uart_busy_flag = true;  
    }
    else if(uart_repsonse_data_varify[0] == CMP_VALID_DATA_BYTE)  
    {
        rst_check_counter = 0x11002233;
        // ACK for 10 log  and epoch on basis of start byte as : C1
       uart_single_log_ack_flag = true;
    }
    /*else if((uart_repsonse_data_varify[0] == SCAN_RESUME_CHK_1) && (uart_repsonse_data_varify[1] == SCAN_RESUME_CHK_2))
    {
        
    }*/
    else 
    {
        rst_check_counter = 0x11002244;
        // Garbage data received through UART
        set_uart_garbage_response_flag = true;
    }
        
}



/* Send UART Start Frame and Wait for Response */
/* Modified version of your existing uart_send_start_frame function */
static uint8_t uart_send_start_frame(void)
{
    rst_check_counter = 0x11002255;
    // Send both bytes without delay
    uart_poll_out(uart_dev, UART_START_FRAME_1);
    uart_poll_out(uart_dev, UART_START_FRAME_2);  // If you have a second byte
    LOG_INF("SENT START FRAME : 0x%02X 0x%02X", UART_START_FRAME_1, UART_START_FRAME_2);
    check_uart_flash_evt_before_rst = true;
    return 0;   // ADDED ON 26 DEC 2025
}


/* Add this function to set RTC from epoch */
static int set_rtc_from_epoch(uint32_t epoch_time)
{
    if (!device_is_ready(rtc_dev)) {
        rst_check_counter = 0x11002266;
        LOG_ERR("RTC device not ready");
        return -ENODEV;
    }

    // Convert epoch to struct tm (using UTC)
    time_t epoch = (time_t)epoch_time;
    struct tm *tm_time = gmtime(&epoch);
    
    if (!tm_time) {
        rst_check_counter = 0x11002277;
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
        rst_check_counter = 0x11002288;
        LOG_ERR("Failed to set RTC time from epoch: %d", err);
        return err;
    }

    // Verify the time was set correctly
    struct rtc_time verify_time;
    err = rtc_get_time(rtc_dev, &verify_time);
    if (err != 0) {
        rst_check_counter = 0x11002299;
        LOG_ERR("Failed to verify RTC time: %d", err);
        return err;
    }
    
    return 0;
}



int pause_scan(void)
{
    int err = bt_scan_stop();
    if(err == 0)
    { 
        rst_check_counter = 0x110022aa;
        LOG_INF("Scan Paused....");
        scan_paused = true; 
        //scan_started_by_stm = false;
       return 0;
    }
    else if (err == -EALREADY) 
    {
        rst_check_counter = 0x110022bb;
       scan_paused = true;
       LOG_INF("Scan Already paused...");
       return 1;
    }
    else if (err) 
    {
        scan_paused = true;
        rst_check_counter = 0x110022cc;
        LOG_ERR("bt_scan_stop failed (err %d)", err);
        return err;
    } 
    
    return 0;    // ADDED ON 26 DEC 2025
}


int resume_scan(void) {
    if (scan_paused) {
        rst_check_counter = 0x110022dd;
        int err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
        if(err == 0) 
        {
            rst_check_counter = 0x110022ee;
            scan_paused = false;
            //scan_started_by_stm = true;
            LOG_INF("Scan Started Successfully....");
            scan_start_chk_counter =  rst_check_counter;
			return 0;
            
        } 
        else 
        {
            rst_check_counter = 0x110022ff;
           LOG_ERR("Failed to start scan: %d", err);
             scan_start_chk_counter =  rst_check_counter;
		   return err;
        }
    }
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
 


 void init_rtc_calender(void) {
	 if (!device_is_ready(rtc_dev)) {
		 LOG_ERR("RTC device not ready");
		 return;
	 }
     
     time_t epoch = app_epoch; // If setting RTC calender using epoch, no need to add/substarct year/month manually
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
   print_current_time();
 }




/* Clear Flash Data */
static int clear_flash_data(void) {
    rst_check_counter = 0x11002300;
    //LOG_INF("Clearing flash data from 0x%08X to 0x%08X", FLASH_BASE_ADDR, FLASH_END_ADDR);
    
    // Erase the entire flash region
    //int err = flash_erase(flash_dev, FLASH_BASE_ADDR, FLASH_END_ADDR - FLASH_BASE_ADDR); // erases from 65000 to 7e000 excluding 7f000 page
    int err = flash_erase(flash_dev, FLASH_BASE_ADDR, FLASH_ERASE_SIZE); // erases from 65000 to 7e000 including 7f000 page
    if (err) {
         rst_check_counter = 0x11002301;
        LOG_ERR("Flash erase failed during cleanup: %d", err);
        return err;
    }
    
    k_sleep(K_MSEC(500));  // Wait for erase completion
    
    // Verify erase operation
    uint8_t verify_buf[64];
    err = flash_read(flash_dev, FLASH_BASE_ADDR, verify_buf, sizeof(verify_buf));
    if (err) {
         rst_check_counter = 0x11002302;
        LOG_ERR("Flash read failed during verification: %d", err);
        return err;
    }
    
    for (int i = 0; i < sizeof(verify_buf); i++) {
        if (verify_buf[i] != 0xFF) {
            LOG_ERR("Flash erase verification failed at byte %d: 0x%02X", i, verify_buf[i]);
            return -EIO;
        }
    }
    LOG_INF("Flash data cleared successfully");
    return 0;
}




static int flash_params_store(void) {
    //rst_check_counter = 0x11002308;
    check_uart_flash_evt_before_rst = true;

    get_rtc_cal_epoch_fwrire();
    
    // Set the current rst_check_counter
    flash_state.rst_check_for_store = hardfault_flash_counter;
    
    // Fill ALL 7 parameters explicitly
    uint32_t write_buf[7];
    write_buf[0] = flash_state.flash_logstorage_next_addr;
    write_buf[1] = flash_state.flashlog_read_addr;
    write_buf[2] = flash_state.flash_datalog_write_count;
    write_buf[3] = flash_state.rtc_calender_epoch;
    write_buf[4] = flash_state.print_scan_device_count;
    write_buf[5] = flash_state.printf_uart_send_datalaog_cnt;
    write_buf[6] = flash_state.rst_check_for_store;
    
    // Erase parameter page first
    int err = flash_erase(flash_dev, FLASH_PARAM_ADDR, FLASH_PAGE_SIZE);
    if (err) {
       // rst_check_counter = 0x11002309;
        LOG_ERR("Failed to erase param page: %d", err);
        return err;
    }
    
    k_sleep(K_MSEC(100));
    flash_state.rst_check_for_store = rst_check_counter;
    write_buf[6] = rst_check_counter;  // Update after sleep

    // Write parameters
    err = flash_write(flash_dev, FLASH_PARAM_ADDR, write_buf, sizeof(write_buf));
    if (err) {
       // rst_check_counter = 0x1100230a;
        LOG_ERR("Failed to write params: %d", err);
        return err;
    }
    
    LOG_INF("Flash PARAMS Updated: next_wr=0x%08X, next_rd=0x%08X, cycle=%d, epoch=%d, scan_cnt=%d, uart_cnt=%d, rst_chk=0x%08X",
           flash_state.flash_logstorage_next_addr, 
           flash_state.flashlog_read_addr, 
           flash_state.flash_datalog_write_count,
           flash_state.rtc_calender_epoch,
           flash_state.print_scan_device_count,
           flash_state.printf_uart_send_datalaog_cnt,
           flash_state.rst_check_for_store);
    
    check_uart_flash_evt_before_rst = false;
    return 0;
}



static void uart_send_stored_logs(void)
{
      rst_check_counter = 0x1100230b;
    int err;
    uint8_t read_buf[LOG_SIZE] = {0};
    uint32_t current_addr = flash_state.flashlog_read_addr;
    int logs_sent = 0;

    // Read and send logs
    if(current_addr < flash_state.flash_logstorage_next_addr) {
          rst_check_counter = 0x1100230c;
        //LOG_INF("Reading log from address: 0x%08X", current_addr);
        for(int i=0;i<UART_SEND_DATALOGS;i++)
        {
        // Read log from flash
        err = flash_read(flash_dev, current_addr, read_buf, LOG_SIZE);
        if (err) {
              rst_check_counter = 0x1100230d;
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
    
    
        k_msleep(500);
        LOG_INF("Successfully sent log from 0x%08X", current_addr);
        logs_sent++;
        
        current_addr = current_addr + LOG_SIZE; 
        memset(&read_buf,0,sizeof(read_buf));
        rst_check_counter = 0x1100230e;
       }
    }
   
}



void erase_flash_pages()
{
      rst_check_counter = 0x1100230f;
    err = clear_flash_data();
       if( err != 0)
       {
          rst_check_counter = 0x11002310;
         err = clear_flash_data();
         if(err != 0)
         {
             rst_check_counter = 0x11002311;
            err = clear_flash_data();
            if(err != 0)
            {
                 rst_check_counter = 0x11002312;
                //LOG_INF(" Fail to erase flash for next datalogs after 3 retry");
            }
         }
       }
        
       k_sleep(K_MSEC(100));
       flash_state.flash_logstorage_next_addr = FLASH_BASE_ADDR;
       flash_state.flashlog_read_addr = FLASH_BASE_ADDR;
       flash_state.flash_datalog_write_count = 0;
       flash_params_store();
}


static int flash_write_buffered_logs(void) {
    if (epoch_wr_counter_check < LOGS_PER_WRITE) 
    {
        rst_check_counter = 0x11002313;
         LOG_INF("Not enough logs to write (%d/%d)",current_log_index_ram, LOGS_PER_WRITE);
        return 0;
    }

    // Added for system reset handling when no flash activity going on
     check_uart_flash_evt_before_rst = true;

     if (flash_state.flash_logstorage_next_addr  >= FLASH_END_ADDR)        
     {
        rst_check_counter = 0x11002314;
        LOG_WRN("Flash memory reached end, wrapping to base 0x%08X", FLASH_BASE_ADDR);
        // *************** 16 sep 25, added for flash erase retry*****
        erase_flash_pages();
        uart_retry_cnt_for_last_logs = 0;
        //********************************************************** 
     }


    for (int i = 0; i < LOGS_PER_WRITE; i++) 
    {
        uint32_t write_addr = flash_state.flash_logstorage_next_addr + (i * LOG_SIZE);

	 
         err = flash_write(flash_dev, write_addr, log_buffer[i], LOG_SIZE);
         if (err != 0) 
         {       
            rst_check_counter = 0x11002315;
            // 16 sep 2025, added for flash write retry in case of fail to write in previous attempt **************
            err = flash_write(flash_dev, write_addr, log_buffer[i], LOG_SIZE);
            if(err != 0)
            {
               rst_check_counter = 0x11002316;
               err = flash_write(flash_dev, write_addr, log_buffer[i], LOG_SIZE);
               if(err != 0)
               {
                 rst_check_counter = 0x11002317;
                 LOG_INF(" Flash Write Fails after 3 Retries...");
                 return err;
               }
            }
             LOG_INF("Failed to write log %d: %d", i, err);
           
        }
        else if(err == 0)
        {
            rst_check_counter = 0x11002318;
           LOG_INF("Writing log %d to 0x%08X Success, first byte: 0x%02X", 
			i, write_addr, log_buffer[i][0]);
            flash_wr_success_count++;
        }

        
        // Verify flash write
        uint8_t verify_buf[LOG_SIZE] = {0};
        err = flash_read(flash_dev, write_addr, verify_buf, LOG_SIZE);
        if (err || memcmp(log_buffer[i], verify_buf, LOG_SIZE) != 0) {
             rst_check_counter = 0x11002319;
            LOG_ERR("Verification failed for log %d at 0x%08X", i, write_addr);
            //return -EIO;
        }
        else
        {
            rst_check_counter = 0x1100231a;
            flash_write_varification_success++;
           LOG_INF(" Flash Write varification Success");
        }

        k_msleep(1);

    }
    
   return 0;
}



/* Process Incoming Data */
static void process_complete_data(const uint8_t *data, size_t len) {
     rst_check_counter = 0x1100231d;
    
    // Now safely store the data
    if (current_log_index_ram < LOGS_PER_WRITE) {
         rst_check_counter = 0x1100231e;
        if(data[0] == CMP_VALID_DATA_BYTE)
        {
             rst_check_counter = 0x1100231f;
          memcpy(log_buffer[current_log_index_ram], data, len);
          current_log_index_ram++;
        
          LOG_INF("Stored log %d/%d in cycle %d", 
               current_log_index_ram, LOGS_PER_WRITE,
               flash_state.flash_datalog_write_count + 1);    
        }
    } 
}



static int flash_datastorage_check()
{
      rst_check_counter = 0x11002320;
    // Check if buffer is full and needs to be written to flash FIRST
      if (current_log_index_ram >= LOGS_PER_WRITE) 
      {
          rst_check_counter = 0x1100232a;
         // LOG_INF("Buffer full! Writing to flash");
          flash_write_buffered_logs();

         //******************* 16 sep 25 added for flash retry ***************************
         if(flash_wr_success_count == LOGS_PER_WRITE)
         {
            rst_check_counter = 0x1100232b;
            LOG_INF("flash_wr_success_count : %d and flash_write_varification_success : %d ",flash_wr_success_count,flash_write_varification_success);
            flash_wr_success_count = 0;
            flash_write_varification_success = 0;

           // Advance pointer & cycle count
           flash_state.flash_logstorage_next_addr += TOTAL_LOG_SIZE;
           flash_state.flash_datalog_write_count++;
           LOG_INF("flash_state.flash_datalog_write_count : %d",flash_state.flash_datalog_write_count);
           // Reset RAM-only index (volatile)
           current_log_index_ram = 0;
           epoch_wr_counter_check = 0;

           memset(log_buffer, 0, sizeof(log_buffer));

            err = flash_params_store();
            if (err) 
            {   
              rst_check_counter = 0x1100231b;
              return err;
            }

          // After 3 cycles (30 logs), trigger UART TX
           if (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES) 
           {
             rst_check_counter = 0x1100231c;
             flash_state.flash_datalog_write_count = 0;
             //LOG_INF("Completed %d cycles → scheduling UART transmission", FLASH_MAX_CYCLES);
             uart_start_frame_send = true;
             uart_retry_count = 0;
           }

          check_uart_flash_evt_before_rst = false; 
          return 0;

         }
         else
         {
            LOG_INF("FLASH WRITE FAILS IN FIRST ATTEMPT....");
            rst_check_counter = 0x1100232c;
            // Erase 10400 bytes for flash retry
            //flash_erase_for_retry();
            erase_flash_pages();
            // Trigger retry event for Flash write to store datalogs.
            flash_write_buffered_logs();
            check_uart_flash_evt_before_rst = false;
            return 1;
         }

        
        //**********************************************************************************
    }  
}


 
/* Initialize Flash System */
void flash_init(void) 
{
    flash_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));
    if (!device_is_ready(flash_dev)) 
    {
       // LOG_ERR("Flash device not ready");
        return;
    }
    
    LOG_INF("Flash system ready, current log index: %d", current_log_index_ram);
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
    rst_check_counter = 0x1100232e;
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    static size_t aborted_len;
    static uint8_t *aborted_buf;
    struct uart_data_t *buf;

    switch (evt->type) {
    case UART_RX_RDY: {
        rst_check_counter = 0x1100232f;
        // New bytes are at buf[offset ... offset+len-1] 
        const size_t off = evt->data.rx.offset;
        const size_t add = evt->data.rx.len;
        LOG_INF(" UART DATA LENGTH : %d and OFFSET : %d",add,off);

        buf = CONTAINER_OF(evt->data.rx.buf, struct uart_data_t, data[0]);
        buf->len = off + add; // total bytes now in rx_a 

         memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
        // Process only the new bytes 
        for (size_t i = 0; i < add; i++) 
        {

            // SUVARNA, UPDATED ON 23rd DEC 2025, TO AVOID UART RX DATA CONFLICTS
            uart_repsonse_data_varify[off + i] = evt->data.rx.buf[off + i];


           // SUVARNA, commented ON 23rd DEC 2025, TO AVOID UART RX DATA CONFLICTS/ SUVARNA, UPDATED ON 23rd DEC 2025, TO AVOID UART RX DATA CONFLICTS, 
           //uart_repsonse_data_varify[i] = evt->data.rx.buf[i];
            LOG_INF(" UART RX DATA - Global Buff : %02x",uart_repsonse_data_varify[i]);
             
        }

         rst_check_counter = 0x11002330;
         chk_data_epoch_ack_flag_set();

        break;
    }

    case UART_RX_DISABLED:
      rst_check_counter = 0x11002331;
        // Should not happen in continuous mode unless error/line ctrl.Re-enable RX defensively on the same buffer. 
        rx_a.len = 0;
        (void)uart_rx_enable(uart_dev, rx_a.data, sizeof(rx_a.data), UART_RX_TIMEOUT);
        break;

    case UART_RX_BUF_REQUEST:
    rst_check_counter = 0x11002332;
        // Single-buffer mode: ignore (we don't provide chained buffers). 
        break;

    case UART_RX_BUF_RELEASED:
    rst_check_counter = 0x11002333;
        // Not used without chained buffers. 
        break;

    case UART_TX_DONE: {
        rst_check_counter = 0x11002334;
        if ((evt->data.tx.len == 0) || (!evt->data.tx.buf)) {
            return;
        }

        if (aborted_buf) {
            rst_check_counter = 0x11002335;
            buf = CONTAINER_OF(aborted_buf, struct uart_data_t, data[0]);
            aborted_buf = NULL;
            aborted_len = 0;
        } else {
            rst_check_counter = 0x11002336;
            buf = CONTAINER_OF(evt->data.tx.buf, struct uart_data_t, data[0]);
        }

        buf = k_fifo_get(&fifo_uart_tx_data, K_NO_WAIT);
        if (!buf) {
            rst_check_counter = 0x11002337;
            return;
        }
        (void)uart_tx(uart_dev, buf->data, buf->len, SYS_FOREVER_MS);
        break;
    }

    case UART_TX_ABORTED: {
        rst_check_counter = 0x11002338;
        if (!aborted_buf) {
            rst_check_counter = 0x11002339;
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
    struct bt_scan_filter_match *filter_match,
    bool connectable) {

   rst_check_counter = 0x1100233a;

}


 static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
    rst_check_counter = 0x1100233b;
   // LOG_WRN("Connecting failed");

}


 static void scan_connecting(struct bt_scan_device_info *device_info,
				   struct bt_conn *conn) {
	 default_conn = bt_conn_ref(conn);
     rst_check_counter = 0x1100233c;
 }
 
 

 
 /* MTU Exchange */
 static void exchange_func(struct bt_conn *conn, uint8_t err, 
						  struct bt_gatt_exchange_params *params) {
                            rst_check_counter = 0x1100233d;
	 if (!err) {
        rst_check_counter = 0x1100233e;
		 uint16_t mtu = bt_gatt_get_mtu(conn);
		 //LOG_INF("Negotiated MTU size is: %d", mtu);
	 } else {
        rst_check_counter = 0x1100233f;
		 //LOG_WRN("MTU exchange failed (err %" PRIu8 ")", err);
	 }
 }
 
 
 static void write_epoch_time_cb(struct bt_conn *conn, uint8_t err,
	struct bt_gatt_write_params *params) {
	 if (err) {
        rst_check_counter = 0x11002340;
		// LOG_ERR("Epoch time write failed (err %d)", err);
	 } else {
          rst_check_counter = 0x11002341;
		 //LOG_INF("Epoch time write successful");
	 }
 }
 


 static void send_epoch_ack_to_tag(struct bt_conn *conn)
{
	 // Get RTC time
	 struct rtc_time current_time;
	 if (rtc_get_time(rtc_dev, &current_time) != 0) 
     {
          rst_check_counter = 0x11002343;
		// LOG_ERR("Failed to read RTC time");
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
	 if (conn) 
     {
		 struct bt_gatt_write_params write_params = {
			 .func    = write_epoch_time_cb,
			 .handle  = 0x0015,
			 .offset  = 0,
			 .data    = &send_epoch_buff,
			 .length  = sizeof(send_epoch_buff),
		 };
 
		 int err = bt_gatt_write(conn, &write_params);
		 if (err) 
         {
              rst_check_counter = 0x11002344;
			 LOG_ERR("Failed to write epoch time (err %d)", err);
		 } 
         else 
         {
            rst_check_counter = 0x11002345;
			LOG_INF("*********************** Sent epoch time to handle 0x0015: %lu **********************", epoch_32bit);
		 }

         print_current_time();
         LOG_INF("\n\n");
	}

 }


 

static uint8_t custom_uart_notify(struct bt_conn *conn,
	struct bt_gatt_subscribe_params *params,
	const void *data, uint16_t len) {
	char addr[BT_ADDR_LE_STR_LEN];
	static uint8_t frame_checksum = 0;
	static uint32_t total_bytes_received = 0;

	if (conn) {
        rst_check_counter = 0x11002349;
		bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	}


	if (!data) {
        rst_check_counter = 0x1100234a;
		received_frames = 0;
		total_bytes_received = 0;
		frame_checksum = 0;
		return BT_GATT_ITER_CONTINUE;
	}

	if (len != FRAME_SIZE) {
        rst_check_counter = 0x1100234b;
		//LOG_ERR("Invalid frame size: %d (expected %d)", len, FRAME_SIZE);
		return BT_GATT_ITER_CONTINUE;
	}

	if (received_frames >= TOTAL_FRAMES) {
        rst_check_counter = 0x1100234c;
		//LOG_WRN("Received extra frame (already have %d frames)", received_frames);
		return BT_GATT_ITER_CONTINUE;
	}

	uint8_t current_checksum = 0;
	for (int i = 0; i < len; i++) {
		current_checksum += ((const uint8_t *)data)[i];
	}

	memcpy(&full_data[received_frames * FRAME_SIZE], data, len);
	received_frames++;
	total_bytes_received += len;
	frame_checksum += current_checksum;


	if (received_frames == TOTAL_FRAMES) {
        rst_check_counter = 0x1100234d;
        uint16_t current_packet_counter = ((full_data[13] << 8) | full_data[14]);  
        uint32_t print_epoch_from_tag = ((full_data[15] << 24) | (full_data[16] << 16) | (full_data[17] << 8) | full_data[18]);
        for(int i=1;i<10;i++)
        {
          current_device_name[i-1] =  full_data[i];
        }
        
        LOG_INF("*********************************  Device name : %s PACKET COUNTER : %d and epoch_from_tag : %d ***************************",current_device_name,current_packet_counter,print_epoch_from_tag);     
		
              if(((strstr(current_device_name,previous_device_name)) == 0) && (current_packet_counter == previous_packet_counter))
              //if(current_packet_counter != previous_packet_counter)
              {
                 rst_check_counter = 0x1100234e;
                 LOG_INF(" ************** Duplicate packet counter for same device.... ***********");
              } 
              else
              {
                 rst_check_counter = 0x1100234f;
                 process_complete_data(full_data, TOTAL_FRAMES * FRAME_SIZE);  // check flash write for data logging.
                 epoch_wr_counter_check++;
                 
             }
            

              if (epoch_wr_counter_check <= LOGS_PER_WRITE)  // write epoch to the tag only when 10 log buffer is empty for next log.
              {
                 rst_check_counter = 0x11002350;
                 send_epoch_ack_to_tag(conn);    // Write epoch to the tag
                 flash_state.print_scan_device_count++;
              }
                
		        received_frames = 0;
		        total_bytes_received = 0;
		        frame_checksum = 0;
                data_non_empty_check = true;
                memset(&full_data,0,sizeof(full_data));
                previous_packet_counter = current_packet_counter;
                memset(&previous_device_name,0,sizeof(previous_device_name));
                memcpy(&previous_device_name,current_device_name,10);
                memset(&current_device_name,0,sizeof(current_device_name));
                
	}

	return BT_GATT_ITER_CONTINUE;
}


 static int bt_custom_subscribe_receive(struct bt_custom_client *custom) 
 {
	 static struct bt_gatt_subscribe_params subscribe_params;
     rst_check_counter = 0x11002351;

	 if (!custom || !custom->conn || !custom->value_handle || !custom->cccd_handle) 
     {
         rst_check_counter = 0x11002352;
		 //LOG_ERR("Invalid custom client parameters");
		 return -EINVAL;
	 }
 
	 memset(&subscribe_params, 0, sizeof(subscribe_params));
	 subscribe_params.value_handle = custom->value_handle;
	 subscribe_params.ccc_handle = custom->cccd_handle;
	 subscribe_params.notify = custom_uart_notify;
	 subscribe_params.value = BT_GATT_CCC_NOTIFY;
	 
     int err = bt_gatt_subscribe(custom->conn, &subscribe_params);
     if (err) 
     {
         rst_check_counter = 0x11002353;
		 //LOG_ERR("Subscription failed: %d", err);
		 return err;
	 }
 
	 return 0;
 }
 
 static uint8_t discover_func(struct bt_conn *conn,
	 const struct bt_gatt_attr *attr,
	 struct bt_gatt_discover_params *params) 
 {
     rst_check_counter = 0x11002354;
	 int err;
	 
	 if (!attr) {
         rst_check_counter = 0x11002355;
		//LOG_INF("Discovery complete in discover function");
		// Assign discovered handles to your client structure
		my_custom_client.conn = conn;
		my_custom_client.value_handle = my_char_handle;   // Set during characteristic discovery
		my_custom_client.cccd_handle  = my_cccd_handle;   // Set during descriptor discovery

		if (bt_custom_subscribe_receive(&my_custom_client)) {
             rst_check_counter = 0x11002356;
			//LOG_INF("Subscription to custom characteristic failed");
		}

		return BT_GATT_ITER_STOP;
	}


	if (params->type == BT_GATT_DISCOVER_PRIMARY) 
    {
         rst_check_counter = 0x11002357;
		struct bt_gatt_service_val *svc = (struct bt_gatt_service_val *)attr->user_data;
		//LOG_INF("Found service, start_handle: 0x%04x, end_handle: 0x%04x", attr->handle, svc->end_handle);

		discover_params.uuid = NULL; // Discover all characteristics
		discover_params.start_handle = attr->handle + 1;
		discover_params.end_handle = svc->end_handle;
		discover_params.type = BT_GATT_DISCOVER_CHARACTERISTIC;
		discover_params.func = discover_func;

		err = bt_gatt_discover(conn, &discover_params);
		if (err) {
             rst_check_counter = 0x11002358;
			//LOG_INF("Characteristic discovery failed (err %d)", err);
		}
		return BT_GATT_ITER_STOP;

	} 
    else if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) 
    {
         rst_check_counter = 0x11002359;
		struct bt_gatt_chrc *chrc = (struct bt_gatt_chrc *)attr->user_data;
		//LOG_INF("Characteristic UUID type: 0x%x", chrc->uuid->type);

		my_char_handle = chrc->value_handle;
		//LOG_INF("Characteristic handle: 0x%04x", my_char_handle);

		// Start descriptor (CCCD) discovery for this characteristic
		discover_params.uuid = BT_UUID_GATT_CCC;
		discover_params.start_handle = my_char_handle + 1;
		discover_params.end_handle = params->end_handle;
		discover_params.type = BT_GATT_DISCOVER_DESCRIPTOR;
		discover_params.func = discover_func;

		err = bt_gatt_discover(conn, &discover_params);
		if (err) {
             rst_check_counter = 0x1100235a;
			//LOG_INF("Descriptor discovery failed (err %d)", err);
		}
		return BT_GATT_ITER_STOP;

	} 
    else if (params->type == BT_GATT_DISCOVER_DESCRIPTOR) 
    {
         rst_check_counter = 0x1100235b;
		// Check if this is the CCCD
		if (bt_uuid_cmp(attr->uuid, BT_UUID_GATT_CCC) == 0) {
             rst_check_counter = 0x1100235c;
			my_cccd_handle = attr->handle;
			//LOG_INF("CCCD handle: 0x%04x", my_cccd_handle);
		}
		// Continue to next attribute if needed
	}

	return BT_GATT_ITER_CONTINUE;
 }


 
 static int start_discovery(struct bt_conn *conn) 
 {
     rst_check_counter = 0x1100235d;
	 int err;
	 
	 //LOG_INF("Starting discovery for custom UUID");
	 char uuid_str[37];
	 bt_uuid_to_str(&custom_uart_uuid.uuid, uuid_str, sizeof(uuid_str));
	 //LOG_INF("Custom UUID: %s", uuid_str);
 
	 discover_params.uuid = &custom_uart_uuid.uuid;
	 discover_params.func = discover_func;
	 discover_params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	 discover_params.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	 discover_params.type = BT_GATT_DISCOVER_PRIMARY;
 
	 err = bt_gatt_discover(conn, &discover_params);
	 if (err) {
         rst_check_counter = 0x1100235e;
		 //LOG_ERR("Custom service discovery failed (err %d)", err);
		 return err;
	 }
	 return 0;
 }
 
 /* NUS Client Implementation */
 static uint8_t nus_client_cb(struct bt_nus_client *nus, const uint8_t *data, uint16_t len) {
     rst_check_counter = 0x1100235f;
	 //LOG_INF("Received %u bytes from NUS", len);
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
          rst_check_counter = 0x11002360;
	 } else {
        rst_check_counter = 0x11002361;
		// /LOG_INF("Security changed: %s (level %d)", addr, level);
	 }

	  err = bt_gatt_dm_start(conn,
					BT_UUID_NUS_SERVICE,
					&discovery_cb,
					&nus_client);
	 if (err) {
        rst_check_counter = 0x11002362;
	 }
	 else{
        rst_check_counter = 0x11002363;
	 }
 }
 

 // Then modify your on_connected and scan_connecting_error functions:
 
 void on_connected(struct bt_conn *conn, uint8_t err) {
    rst_check_counter = 0x11002364;
    //print_current_time();
    scan_paused = true; 
    memset(&full_data,0,sizeof(full_data));
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
 
	 if (err) {
        rst_check_counter = 0x11002365;
		 /*LOG_INF("Failed to connect to %s, 0x%02x %s\n", addr, err,
			 bt_hci_err_to_str(err));*/
             LOG_INF("Conn fail err code: %d",err);
 
		 if (default_conn == conn) {
            rst_check_counter = 0x11002366;
			 bt_conn_unref(default_conn);
			 default_conn = NULL;
		 }
 
		 const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);
		 if (addr_ptr && bt_addr_le_cmp(addr_ptr, &last_connected_addr) == 0) {
            rst_check_counter = 0x11002366;
			 connection_attempts++;
		 } else {
            rst_check_counter = 0x11002367;
			 bt_addr_le_copy(&last_connected_addr, addr_ptr);
			 connection_attempts = 1;
		 }
 
		 if (connection_attempts >= MAX_CONNECTION_ATTEMPTS) {
            rst_check_counter = 0x11002367;
			 /*LOG_WRN("Max connection attempts (%d) reached for %s - giving up",
					MAX_CONNECTION_ATTEMPTS, addr);*/
			 connection_attempts = 0;
			 k_sleep(K_MSEC(5000)); // Wait longer before retrying
		 }
 
		 k_sleep(K_MSEC(1000));
		 int scan_err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
		 if (scan_err) {
            rst_check_counter = 0x11002368;
			 //LOG_ERR("Scanning failed to start (err %d)", scan_err);
		 }
		 return;
	 }
     
     ble_comm_check_flag = true;
	 // Connection successful - reset counter
	 connection_attempts = 0;
	 count = 0;
     rst_check_counter = 0x11002369;
	 LOG_INF("Connected: %s", addr);
 
	 static struct bt_gatt_exchange_params exchange_params;
	 exchange_params.func = exchange_func;
	 err = bt_gatt_exchange_mtu(conn, &exchange_params);
	 if (err) {
        rst_check_counter = 0x1100236a;
		 //LOG_WRN("MTU exchange failed (err %d)", err);
	 }
 
	 start_discovery(conn);
 }

 
 static void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    rst_check_counter = 0x1100236b;
    char mac_addr_str[BT_ADDR_LE_STR_LEN];  // Renamed to avoid conflict
    bt_addr_le_to_str(bt_conn_get_dst(conn), mac_addr_str, sizeof(mac_addr_str));

    LOG_INF("Disconnected: %s (reason 0x%02x)\n", mac_addr_str, reason);

    // Reset state and clean up
    received_frames = 0;
    my_char_handle = 0;
    my_cccd_handle = 0;

    if (default_conn != conn) {
        rst_check_counter = 0x1100236c;
        LOG_INF("on_disconnected:default_conn != conn");
        return;
    }
    
    // Store the last connected address
    const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);  // Renamed
    if (addr_ptr) {
        rst_check_counter = 0x1100236d;
        bt_addr_le_copy(&last_connected_addr, addr_ptr);
    }
    
    bt_conn_unref(default_conn);
    default_conn = NULL;

    ble_data_ready_flag = true;
   rst_check_counter = 0x1100236e;
}

 static void discovery_complete(struct bt_gatt_dm *dm, void *context)
 {
     rst_check_counter = 0x1100236f;

	 bt_gatt_dm_data_print(dm);
 
	 struct bt_conn *conn = bt_gatt_dm_conn_get(dm);
	 ARG_UNUSED(conn);
	 //start_discovery(conn);
 
	 bt_gatt_dm_data_release(dm);
   
 }
 
 
 static void discovery_service_not_found(struct bt_conn *conn, void *context) {
     rst_check_counter = 0x11002370;
	 //LOG_ERR("Service not found");
 }
 
 static void discovery_error(struct bt_conn *conn, int err, void *context) {
     rst_check_counter = 0x11002371;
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
	 //LOG_INF("Pairing completed: %s, bonded: %d", addr, bonded);
 }
 
 static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason) {
	 char tag_mac_addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), tag_mac_addr, sizeof(tag_mac_addr));
	 /*LOG_WRN("Pairing failed conn: %s, reason %d %s", addr, reason,
		bt_security_err_to_str(reason));*/
 }
 




 BT_SCAN_CB_INIT(scan_cb, scan_filter_match, NULL,
    scan_connecting_error, scan_connecting);


/* Explicit scan parameters: timeout = 0 => infinite scan */
static struct bt_le_scan_param scan_param = {
    .type     = BT_LE_SCAN_TYPE_ACTIVE,
    .options  = BT_LE_SCAN_OPT_NONE,
    .interval = BT_GAP_SCAN_FAST_INTERVAL,
    .window   = BT_GAP_SCAN_FAST_WINDOW,
    .timeout  = 0,   /* infinite scanning */
};

    static int scan_init(void) {
        int err;
        struct bt_scan_init_param scan_init = {
        .connect_if_match = 1,
        .scan_param       = &scan_param,   /* use our params */
        .conn_param       = NULL,          /* BT_LE_CONN_PARAM_DEFAULT */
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

    



void check_uart_retry_tmr_to_start()
{
     rst_check_counter = 0x11002372;
    check_uart_flash_evt_before_rst = false;
    uint32_t logs_written = (flash_state.flash_logstorage_next_addr - flash_state.flashlog_read_addr) / LOG_SIZE;
   LOG_INF(" CALCULATED LOGS AVAILABLE IN FLASH : %d",logs_written);
    if (!uart_retry_timer_started && (logs_written % UART_SEND_DATALOGS == 0) && (logs_written != 0))
    {
        rst_check_counter = 0x11002373;
        app_uart_retry_timer_start();
        // LOG_INF(" UART RETRY TMR starts.....");
    }
    else if (!uart_retry_timer_started && (logs_written < UART_SEND_DATALOGS))
    {
         rst_check_counter = 0x11002374;
         resume_scan();
    }
}


void set_rtc_cal_from_stm32_epoch()
{
     rst_check_counter = 0x11002375;
    get_rtc_cal_epoch_fwrire();
    uint32_t epoch_diff_calculated = received_epoch - flash_state.rtc_calender_epoch;

    LOG_INF("Epoch from STM32 is : %d AND EPOCH DIFF IS : %d",received_epoch,epoch_diff_calculated);
    if((received_epoch >= flash_state.rtc_calender_epoch ) && (epoch_diff_calculated <= COMP_EPOCH_DIFF_WITH_STM))
    {
         rst_check_counter = 0x11002376;
        LOG_INF("Setting RTC CAL from STM32 Epoch with difference : %d",(received_epoch - flash_state.rtc_calender_epoch));
         // Set RTC from received epoch
        set_rtc_from_epoch(received_epoch);
        flash_params_store();
              
    }
}

void set_rtc_cal_from_stm_initial()
{
    rst_check_counter = 0x11002377;
    get_rtc_cal_epoch_fwrire();
    uint32_t epoch_diff_calculated =(received_epoch < flash_state.rtc_calender_epoch) ? (flash_state.rtc_calender_epoch - received_epoch) : (received_epoch - flash_state.rtc_calender_epoch);

    LOG_INF("Epoch from STM32 is : %d AND EPOCH DIFF IS : %d",received_epoch,epoch_diff_calculated);
   
    rst_check_counter = 0x88;
    //if((received_epoch >= flash_state.rtc_calender_epoch) && (epoch_diff_calculated >= RTC_CAL_SET_DIFF_CHK));
    if(((received_epoch < flash_state.rtc_calender_epoch)&&(epoch_diff_calculated <= RTC_CAL_SET_DIFF_CHK)) || ((flash_state.rtc_calender_epoch < received_epoch)&&(epoch_diff_calculated >= RTC_CAL_SET_DIFF_CHK)))
    {
         rst_check_counter = 0x11002378;
        LOG_INF("Setting RTC CAL from STM32 Epoch with difference : %d",(received_epoch - flash_state.rtc_calender_epoch));
         // Set RTC from received epoch
        set_rtc_from_epoch(received_epoch);
        flash_params_store();  
        rst_check_counter = 0x99;     
    }
}




void print_ble_mac_address(void)
{
	bt_addr_le_t addr;
	size_t count = 1;
	char print_scanner_mac_id[BT_ADDR_LE_STR_LEN];
	
	bt_id_get(&addr, &count);
	bt_addr_le_to_str(&addr, print_scanner_mac_id, sizeof(print_scanner_mac_id));
	LOG_INF("Device BLE MAC address: %s\n", print_scanner_mac_id);
}


static void log_reset_reason(void)
{
     rst_check_counter = 0x11002380;
    reas = NRF_POWER->RESETREAS;  // read RAW reset reason

    LOG_INF("---------------------- RESETREAS REG VALUE = 0x%08x ------------------------", reas);
    LOG_INF("RESETREAS = 0x%08x", reas);

    // Optional: clear all bits that were set
    NRF_POWER->RESETREAS = reas;
}





//------------------------ MAIN LOOP EXECUTION STARTS ---------------------------

 int main(void)
 {

    gpio_pin_configure_dt(&xtal_1,GPIO_DISCONNECTED);
    gpio_pin_configure_dt(&xtal_2,GPIO_DISCONNECTED);
    gpio_pin_configure_dt(&rst,GPIO_DISCONNECTED);
    gpio_pin_configure_dt(&nfc1,GPIO_DISCONNECTED);
    gpio_pin_configure_dt(&nfc2,GPIO_DISCONNECTED);
	 int err;
     LOG_INF("\n\n\n\n--------------------------------- BLE SCANNER APPLICATION STARTED WITH TIMESTAMP : %d --------------------------------------", app_epoch);
     LOG_INF("################## ###########################################################################################################");
  
	// print_ble_mac_address();
    log_reset_reason();

  	 err = bt_conn_auth_cb_register(&conn_auth_callbacks);
	 if (err) {
		 //LOG_ERR("Failed to register authorization callbacks.");
		 return 0;
	 }
 
	 err = bt_conn_auth_info_cb_register(&conn_auth_info_callbacks);
	 if (err) {
		// LOG_INF("Failed to register authorization info callbacks.\n");
		 return 0;
	 }
 
	 err = bt_enable(NULL);
	 if (err) {
		 //LOG_ERR("Bluetooth init failed (err %d)", err);
		 return 0;
	 }
	 LOG_INF("Bluetooth initialized for device 3 with UART 10 logs...");
 
	 if (IS_ENABLED(CONFIG_SETTINGS)) {
		 settings_load();
	 }


     init_rtc_calender();
	 flash_init();
     read_flash_params();   // Update/assign variables after RESET
     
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
 
 
	// LOG_INF("Starting Bluetooth Central UART example\n");
	print_ble_mac_address();
    app_timers_init();

    //app_reset_timer_start();
    
    uart_send_start_frame();
    uart_response_timer_start();
	 
    
      /*//19dec 2025, commented for smooth scan start aftre uart response or timeout for initial 0xB1 0x01 frame
      err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
	  LOG_INF("Scanning successfully started Initially with err code : %d",err);*/

      hardfault_ram_backup = hardfault_counter_check;

    LOG_INF("===============++++++++++++++++++++++++++++++++hard fault Count = %x", hardfault_ram_backup); 
      
    



     for (;;) {

          // 1] Feed watchdog regularly
          feed_watchdog();
             
    
          // 2] On ble device Disconnect check and execute flash write
          if(ble_data_ready_flag == true) 
          {
             rst_check_counter = 0x11002390;
             ble_data_ready_flag = false;  
             ble_comm_check_flag = false; 
             //25DEC 2025, feed wdt
             err = wdt_feed(wdt_dev, wdt_channel_id);
             LOG_INF(" WDT FEED in DISCONN. LOOP ERR CDOE : %d  ",err);

            
             LOG_INF("\n\n\n ----------- DATA LOG COUNT IN SCANNER  : %d ,  UART LOG SENT COUNT in SCANNER : %d  , RESETREAS in Scanner = 0x%08x--------------",flash_state.print_scan_device_count,flash_state.printf_uart_send_datalaog_cnt,reas);
             LOG_INF("----------- PASS COUNTER from STM32 : %d , STM_32 TID CNT  : %d , EPOCH FROM STM32 :%d , STM32 Initial Time : %d , STM32 RST REASON : %d-------------",stm32_tid_cntr,stm_log_stored_cnt,received_epoch,stm32_initial_time,stm32_rst_reson);

              if(data_non_empty_check == true)
              {
                 LOG_INF("IN:    if(data_non_empty_check == true)");
                 data_non_empty_check = false;
                 rst_check_counter = 0x33;
                 flash_datastorage_check();
                 rst_check_counter = 0x44;
              }
            
          // SUVARNA, DELAY ADDED ON 21th DEC 2025, for resuming scan after 1 sec of flash write
              k_msleep(1000);   
              err = resume_scan();
              LOG_INF("OUT:    if(data_non_empty_check == true)");
        }


        // 3] Handle UART WAKE-UP FRAME SEND when flash cycles complete
        if(uart_start_frame_send ==true) 
       {
          LOG_INF("IN:  if ((uart_start_frame_send ==true) || (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES))  ");
          rst_check_counter = 0x11002304;
          rst_check_counter = 0x66;

          uart_start_frame_send = false;
          flash_state.flash_datalog_write_count = 0;
        
          
          pause_scan();
          err = uart_send_start_frame();
          uart_response_timer_start();
          memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
          LOG_INF("OUT: if ((uart_start_frame_send ==true) || (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES)) ");
        } 
    

        // 4] Handle UART DATALOG SEND on ACK FROM STM32
        if((uart_datalogs_send_ack_flag == true) && (scanner_uart_active_flag == true))
        {
            LOG_INF("IN:      if((uart_datalogs_send_ack_flag == true) && (scanner_uart_active_flag == true))");
            rst_check_counter = 0x77;

           uart_datalogs_send_ack_flag = false; 
           scanner_uart_active_flag = false;
           uart_response_timer_stop();
           pause_scan();

           received_epoch = ((uart_repsonse_data_varify[4] << 24) | (uart_repsonse_data_varify[5] << 16) | (uart_repsonse_data_varify[6] << 8) | uart_repsonse_data_varify[7]);
           set_rtc_cal_from_stm_initial();
           stm32_initial_time = ((uart_repsonse_data_varify[8] << 24) | (uart_repsonse_data_varify[9] << 16) | (uart_repsonse_data_varify[10] << 8) | uart_repsonse_data_varify[11]);
           stm32_rst_reson = uart_repsonse_data_varify[12];
           LOG_INF(" Received Initial Time from STM32 : %d and STM32 RST REASON : %d ",stm32_initial_time,stm32_rst_reson);

           uint32_t logs_written = (flash_state.flash_logstorage_next_addr - flash_state.flashlog_read_addr) / LOG_SIZE;
           if (!uart_retry_timer_started && (logs_written % UART_SEND_DATALOGS == 0) && (logs_written != 0))
           {
            LOG_INF("IN:       if (!uart_retry_timer_started && (logs_written % UART_SEND_DATALOGS == 0) && (logs_written != 0))");
              uart_send_stored_logs();
              uart_response_timer_start();  
              rst_check_counter = 0xAA; 
              LOG_INF("OUT:       if (!uart_retry_timer_started && (logs_written % UART_SEND_DATALOGS == 0) && (logs_written != 0))");
           }
           else if (!uart_retry_timer_started && (logs_written < UART_SEND_DATALOGS))
           {
            LOG_INF("IN:       else if (!uart_retry_timer_started && (logs_written < UART_SEND_DATALOGS))");
              check_uart_flash_evt_before_rst = false;
              resume_scan();
              //LOG_INF(" Scan Resumed in WAKEU Frame ACK Loop...");
              rst_check_counter = 0xBB;
              LOG_INF("OUT:       else if (!uart_retry_timer_started && (logs_written < UART_SEND_DATALOGS))");
           }
           LOG_INF("OUT:      if((uart_datalogs_send_ack_flag == true) && (scanner_uart_active_flag == true))");                      
        }




        // 5] Check and compare ACK received from STM32 for datalog sent, and start scanning
        if((uart_single_log_ack_flag == true) && (scanner_uart_active_flag == true))
        {
            uart_single_log_ack_flag = false;
            scanner_uart_active_flag = false;

            uart_response_timer_stop();
            pause_scan();

            rst_check_counter = 0xCC;

            stm32_tid_cntr = ((uart_repsonse_data_varify[9] << 24) | (uart_repsonse_data_varify[10] << 16) | (uart_repsonse_data_varify[11] << 8) | uart_repsonse_data_varify[12]);
            stm_log_stored_cnt = ((uart_repsonse_data_varify[13] << 24) | (uart_repsonse_data_varify[14] << 16) | (uart_repsonse_data_varify[15] << 8) | uart_repsonse_data_varify[16]);
            LOG_INF(" --------- PASS COUNTER from STM32 : %d AND STM_32 TID CNT : %d -----------",stm32_tid_cntr,stm_log_stored_cnt);
          
             if((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3]))
             {
                LOG_INF("IN:        if((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3]))");
                flash_state.flashlog_read_addr = (flash_state.flashlog_read_addr + (UART_SEND_DATALOGS * LOG_SIZE));
                flash_state.printf_uart_send_datalaog_cnt = flash_state.printf_uart_send_datalaog_cnt + UART_SEND_DATALOGS; 
                flash_params_store();

                rst_check_counter = 0xDD;

                 for(int i=0;i<5;i++)
                 {
                    LOG_INF("uart ack for single log from STM32 : %02x AND Scanner data byte : %02x AND UART DATA SEND CNT : %d",uart_repsonse_data_varify[i],uart_singlelog_ack_chk[i],flash_state.printf_uart_send_datalaog_cnt);
                 }
                 memset(&uart_singlelog_ack_chk,0,sizeof(uart_singlelog_ack_chk));
 

                //Set RTC Calendar using Epoch Received From STM32
                received_epoch = (uart_repsonse_data_varify[5] << 24) | (uart_repsonse_data_varify[6] << 16) | (uart_repsonse_data_varify[7] << 8) | uart_repsonse_data_varify[8];
                set_rtc_cal_from_stm32_epoch();
                if(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)
                {
                    LOG_INF("IN:      if(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)  ");
                   
                    uart_send_start_frame();
                    uart_response_timer_start();

                    rst_check_counter = 0xEE;
                    LOG_INF("OUT:      if(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)  ");
                }
                else
                { 
                   LOG_INF("IN:      else(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)  ");
                   check_uart_retry_tmr_to_start();
                   rst_check_counter = 0xFF;
                   LOG_INF("OUT:      else(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)  ");
                }   
              
              LOG_INF("OUT:        if((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3]))");  
            }
            else
            {
                LOG_INF("IN:        ELSE((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3]))");
                check_uart_retry_tmr_to_start();
                rst_check_counter = 0x1100;
                LOG_INF("OUT:        if((uart_repsonse_data_varify[1] == uart_singlelog_ack_chk[0]) && (uart_repsonse_data_varify[2] == uart_singlelog_ack_chk[1]) && (uart_repsonse_data_varify[3] == uart_singlelog_ack_chk[2]) && (uart_repsonse_data_varify[4] == uart_singlelog_ack_chk[3]))");
            }
            
        }

        

 
        // 6] Start Retry timer when get NACK flag from STM32 for WAKE-UP FRAME
         if((uart_busy_flag == true) && (scanner_uart_active_flag == true))
         {
            LOG_INF("IN:------------  UART BUSY.. -------------");
            uart_busy_flag = false;
            scanner_uart_active_flag = false;
            uart_response_timer_stop();
            pause_scan();

            check_uart_retry_tmr_to_start();
            //LOG_INF("\n SCAN START AFTER UART BUSY CHECK...");
            rst_check_counter = 0x1111;
            LOG_INF("OUT: ------------ UART BUSY..  ------------");
         }


        // 7] Start Retry timer when response timer timeout due to no response from STM32 for WAKE-UP FRAME or DATALOG ACK
        if((uart_response_timeout_flag == true) && (scanner_uart_active_flag == true))
        {
            LOG_INF("IN: --------- response tmr timeout ---------");
            //LOG_INF(" UART rsp. timeout, starting retry timer");
            uart_response_timeout_flag = false;
            uart_res_tmr_started_flag = false;
            scanner_uart_active_flag = false;
            pause_scan();
            check_uart_retry_tmr_to_start();
            rst_check_counter = 0x1122;
            LOG_INF("OUT: --------- response tmr timeout ---------");
        }


        
        // 8] On UART Garabge Response from STM32, decide retry timer start or scan start
         if((set_uart_garbage_response_flag == true) && (scanner_uart_active_flag == true))
         {
            LOG_INF("IN: ---------- UART GARBAGE DATA RESPONSE -------------");
            LOG_INF("set_uart_garbage_response_flag : %d",set_uart_garbage_response_flag);
            set_uart_garbage_response_flag = false;
            scanner_uart_active_flag = false;
           
           // Stop epoch response timer.
           uart_response_timer_stop();
           pause_scan();
           
           check_uart_retry_tmr_to_start();
           rst_check_counter = 0x1133;
           LOG_INF("OUT: ---------- UART GARBAGE DATA RESPONSE -------------"); 
        }


        // 9] Check Periodic SystemReset for Reliable performance
        if((check_uart_flash_evt_before_rst == false) && (current_log_index_ram == 0) && (uart_retry_timer_started != true))
        {
           check_system_reset();
        }

        k_sleep(K_MSEC(100));
    }
 }
 


 // ***********************  last updated code : 26th DEC 2025, 03:25 PM  ********************

// Update or set RTC calender to the current time always before flashing code to scanner.



// 9th DEC 2025, IMPLEMENTATION NEED TO DO :
// 1] Implement for scan start only when cmd from STM32
// 2] Need to update code for storing local 10 log buffer in the internal flash when hardfault occurs to avoid data losses (check for RAM Retention).
// 3] Need to test wheather we can able to write 10log data i.e. apprx. 11 KB to internal flash in hardfault handler, if yes stored lo log local buffer buffer data to internal flash 
// to make flash avialble for hardfault data storage send logs to stm32 in 40 logs at a time and use remaning flash for hardfault data storage



//18th DEC 2025, 
// 1] hardfault for scanner 1 from -> flash write_success 
// 2] 15dec 25 log observation, -> 
// 3] Need to confirm -> it is possible to retain RAM buffer (10 log global buff) after system reset.
// 4] Think about flash partition for-> application, user data storage and backup data storage
// 5] Need to add condition for scan start i.e. when scan started stop uart response and retry timer

//19th DEC 2025, CODE UPDATED
// 1] When code reset or execute for first time it will initiate wakeup frame for RTC cal set,
// do not start scan initially and not add condition for check scan or retry timer start, it will check when--->
// response from stm32 for wake up frame  or invalid repsonse or timeout


// NEED TO TEST FOR % SEC DELAT FOR DATALOG SENT THROUGH UART FRON delay in on_comnnected callback() on error and in uart rx enable for 5 sec timeout 