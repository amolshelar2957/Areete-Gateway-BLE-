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


static int64_t last_reset_check_time = 0;
static bool system_reset_scheduled = false;

static const struct device *wdt_dev;
static int wdt_channel_id;

static bool epoch_reception_in_progress = false;
static uint8_t epoch_buffer[4];  // 32-bit epoch time

// Add this function prototype at the top (before handle_uart_epoch_reception)
static int set_rtc_from_epoch(uint32_t epoch_time);


#define UART_RETRY_ATTEMPTS 3          // 3 retry attempts as requested
#define UART_RETRY_INTERVAL_MS 60000    // 1 second between retries (adjust as needed)
#define FLASH_MAX_CYCLE_COUNT 1000     // Your maximum flash cycle count
 
/* Flash Configuration */
#define FLASH_BASE_ADDR        0x00065000
#define FLASH_END_ADDR         0x0007E000
#define FLASH_PARAM_ADDR       0x0007F000  // For storing pointers
#define FLASH_PAGE_SIZE        4096
#define LOG_SIZE               1040
#define LOGS_PER_WRITE         10        // Number of logs to buffer before flash write
#define TOTAL_LOG_SIZE         (LOG_SIZE * LOGS_PER_WRITE)
#define FLASH_MAX_CYCLES       1 //5           // Number of write cycles before sending via UART
#define CMP_VALID_DATA_BYTE 0xC1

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
 
 #define MAX_LOGS 3
 //static uint8_t log_buffer[MAX_LOGS][TOTAL_FRAMES * FRAME_SIZE];
  
bool uart_busy_flag = false;
bool uart_datalogs_send_ack_flag = false;
bool uart_datalogs_send_succ_flag = false;
bool data_non_empty_check = false;
bool check_uart_txdata_flag = false;
bool set_uart_garbage_response_flag = false;



 uint8_t globalupper[1040]={0};
 int globalupper_index=0;
 uint8_t uart_repsonse_data_varify[6] = {0};
static struct uart_data_t rx_a;   /* single RX buffer */

 uint8_t count= 0;
 uint8_t count_discon=0;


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
 


 
/* Global Variables */
static uint8_t log_buffer[LOGS_PER_WRITE][LOG_SIZE];
static struct flash_params flash_state;
static const struct device *flash_dev;
static bool uart_tx_flag = false;
static bool uart_start_frame_send = false;
static bool scan_paused = false;
static bool epoch_send_in_progress = false;
static int uart_retry_count = 0;
static struct k_work_delayable uart_retry_work;
bool ble_data_ready_flag = false;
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
// Global variables for flash parameters (like main.c)

uint32_t read_flash_buff[3] = {0};
uint32_t flash_wr_params[3] = {0};
int err = 0;
uint32_t required_space = TOTAL_LOG_SIZE;
uint8_t flash_write_varification_success = 0;
uint8_t flash_wr_success_count = 0;


// Modify your flash_params structure
struct flash_params {
    uint32_t flash_logstorage_next_addr;
    uint32_t flashlog_read_addr;
    uint32_t  flash_datalog_write_count;
};

// Add this global variable for RAM-only index
static uint8_t current_log_index_ram = 0;
 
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
 static uint8_t full_data[TOTAL_FRAMES * FRAME_SIZE];
 static size_t received_frames = 0;
 static uint8_t uart_data[TOTAL_DATA_SIZE];
 static int current_chunk = 0;
 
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
 static void auth_passkey_display(struct bt_conn *conn, unsigned int passkey);
 static void auth_cancel(struct bt_conn *conn);
 static void pairing_complete(struct bt_conn *conn, bool bonded);
 static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason);
 static void print_current_time_t(struct bt_conn *conn);
 static int flash_params_store(void);
static int uart_send_stored_logs(void);
static void handle_uart_start_frame_send(void);
static int uart_wait_for_ack(void);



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
int reset_timer_count_chk = 0;

// Expiry/stop handlers 
static void uart_retry_timer_timeout(struct k_timer *timer_id);
static void uart_retry_timer_stopped(struct k_timer *timer_id);
static void reset_timer_timeout(struct k_timer *timer_id);
static void reset_timer_stopped(struct k_timer *timer_id);
static void uart_resp_timeout_handle(struct k_timer *timer_id); 
static void uart_resp_timeout_stop(struct k_timer *timer_id);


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
  LOG_INF(" UART resp. timeout timer stopped.");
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
    k_timer_start(&uart_res_timeout_timer, K_SECONDS(10), K_NO_WAIT);
    LOG_INF(" UART resp. timer stared...");
}

void uart_response_timer_stop(void)
{
    k_timer_stop(&uart_res_timeout_timer);
}

 //**************************************************************************** */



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

            // Fill flash write param buffer 
            flash_wr_params[0] = flash_state.flash_logstorage_next_addr;
            flash_wr_params[1] = flash_state.flashlog_read_addr;
            flash_wr_params[2] = flash_state.flash_datalog_write_count;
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
    /*static int64_t last_feed_time = 0;
    int64_t current_time = k_uptime_get();
    
    if (current_time - last_feed_time >= WDT_FEED_INTERVAL_MS) {
        wdt_feed(wdt_dev, wdt_channel_id);
        last_feed_time = current_time;
    }*/
   wdt_feed(wdt_dev, wdt_channel_id);
}


/* UART Response Handler */
static void handle_uart_response(uint8_t data_byte)
{
    //LOG_INF(" rx data : %02x",data_byte);
    static uint8_t response_index = 0;
    static uint8_t epoch_response_buffer[5] = {0};
    
    if (response_index < sizeof(epoch_response_buffer)) {
        epoch_response_buffer[response_index++] = data_byte;
    }
    
    if((epoch_response_buffer[0] == UART_DATASEND_ACK_BYTE_1) && (epoch_response_buffer[1] == UART_DATASEND_ACK_BYTE_2) && (epoch_response_buffer[2] == UART_DATASEND_ACK_BYTE_3) && (epoch_response_buffer[3] == UART_DATASEND_ACK))
    {
        // ACK
        uart_datalogs_send_ack_flag = true;
    }
    else if((epoch_response_buffer[0] == UART_DATASEND_ACK_BYTE_1) && (epoch_response_buffer[1] == UART_DATASEND_ACK_BYTE_2) && (epoch_response_buffer[2] == UART_DATASEND_ACK_BYTE_3) && (epoch_response_buffer[3] == UART_DATASEND_NACK))
    {
        // NACK
        uart_busy_flag = true;
        
    }
    // Check if we've received complete epoch response (5 bytes: 0xA1 + 4-byte epoch)
    else if (response_index >= 5) {
        if (epoch_response_buffer[0] == 0xA1) {
            // Extract epoch time from bytes 1-4
            uint32_t received_epoch = (epoch_response_buffer[1] << 24) | 
                                     (epoch_response_buffer[2] << 16) | 
                                     (epoch_response_buffer[3] << 8) | 
                                     epoch_response_buffer[4];
            
            //LOG_INF("Received epoch time from STM32: %lu", received_epoch);
            
            // Set RTC from received epoch
            set_rtc_from_epoch(received_epoch);
            
            uart_response_type = UART_RESPONSE_EPOCH_ACK;
        }
        else {
            uart_response_type = UART_RESPONSE_GARBAGE;
            //LOG_INF("Invalid epoch response format");
            resume_scan();
        }
        for(int i=0;i<5;i++){
            //LOG_INF("epoch_response_buffer[%d]: 0x%02X",i,epoch_response_buffer[i]);
        }
        
        uart_response_received = true;
        //LOG_INF("uart_response_received : %d",uart_response_received);
        response_index = 0; // Reset for next response
    }
}

void chk_data_epoch_ack_flag_set()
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
    // Check if we've received complete epoch response (5 bytes: 0xA1 + 4-byte epoch)
    else if (uart_repsonse_data_varify[0] == 0xA1) {
           // Stop epoch response timer.
           uart_response_timer_stop();
            // Extract epoch time from bytes 1-4
            uint32_t received_epoch = (uart_repsonse_data_varify[1] << 24) | 
                                     (uart_repsonse_data_varify[2] << 16) | 
                                     (uart_repsonse_data_varify[3] << 8) | 
                                     uart_repsonse_data_varify[4];
            
            //LOG_INF("Received epoch time from STM32: %lu", received_epoch);
            
            // Set RTC from received epoch
            set_rtc_from_epoch(received_epoch);
            
            uart_response_type = UART_RESPONSE_EPOCH_ACK;
            check_uart_txdata_flag = true;
        }
        else {
            //LOG_INF("Invalid UART response format, resuming scan...");
            set_uart_garbage_response_flag = true;
            // resume_scan();  // Commented to resolve UART garbage RX data received issue, 
           //need to test and debug for direct scan start condition added on flag basis

        }
        
       // uart_response_received = true;
        
        
    }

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
    //LOG_INF("Sending start frame: 0x%02X", UART_START_FRAME_1);
    
    // Send both bytes without delay
    uart_poll_out(uart_dev, UART_START_FRAME_1);
    uart_poll_out(uart_dev, UART_START_FRAME_2);  // If you have a second byte
   // LOG_INF("Sent bytes: 0x%02X 0x%02X", UART_START_FRAME_1, UART_START_FRAME_2);
    
    // Set expected response length for data ACK/NACK (4 bytes)
    uart_expected_length = 4;
    uart_response_received = false;
    uart_response_type = UART_RESPONSE_NONE;
    memset(uart_response_data, 0, sizeof(uart_response_data));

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
        .tm_year = tm_time->tm_year + 1900,  // Full year (e.g., 2025)
        .tm_mon = tm_time->tm_mon + 1,       // 1-12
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

    /*LOG_INF("RTC set successfully from received epoch: %04d-%02d-%02d %02d:%02d:%02d",
           set_time.tm_year, set_time.tm_mon, set_time.tm_mday,
           set_time.tm_hour, set_time.tm_min, set_time.tm_sec);
    
    LOG_INF("RTC verified time: %04d-%02d-%02d %02d:%02d:%02d",
           verify_time.tm_year, verify_time.tm_mon, verify_time.tm_mday,
           verify_time.tm_hour, verify_time.tm_min, verify_time.tm_sec);*/
    
    return 0;
}


/* Scan Control Functions */
/* Change signature from void pause_scan(void) to: */
int pause_scan(void)
{
    int err = bt_scan_stop();
    if (err) {
        LOG_ERR("bt_scan_stop failed (err %d)", err);
        return err;
    }
    //LOG_INF("Scan stopped");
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
}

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
			   now.tm_year, now.tm_mon, now.tm_mday,
			   now.tm_hour, now.tm_min, now.tm_sec);
	 }
 }
 
 void init_rtc_calender(void) {
	 if (!device_is_ready(rtc_dev)) {
		 LOG_ERR("RTC device not ready");
		 return;
	 }
 
	 time_t epoch = 1758627086; // Jan 1, 2025
	 struct tm *tm = gmtime(&epoch);
	 struct rtc_time set_time = {
		 .tm_year = tm->tm_year + 1900,
		 .tm_mon = tm->tm_mon + 1,
		 .tm_mday = tm->tm_mday,
		 .tm_hour = tm->tm_hour,
		 .tm_min = tm->tm_min,
		 .tm_sec = tm->tm_sec
	 };
 
	 if (rtc_set_time(rtc_dev, &set_time) != 0) {
		 LOG_ERR("Failed to set RTC time");
	 }
 }


/* Clear Flash Data */
static int clear_flash_data(void) {
    /*LOG_INF("Clearing flash data from 0x%08X to 0x%08X", 
           FLASH_BASE_ADDR, FLASH_END_ADDR);*/
    
    // Erase the entire flash region
    int err = flash_erase(flash_dev, FLASH_BASE_ADDR, FLASH_END_ADDR - FLASH_BASE_ADDR);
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

static void handle_uart_start_frame_send(void) {
    
    // Check if we've reached max flash cycles AND have data to send
    if ((uart_start_frame_send ==true) || (flash_state.flash_datalog_write_count == FLASH_MAX_CYCLES)) {
       // return;
    //}
    
    uart_start_frame_send = false;
    flash_state.flash_datalog_write_count = 0;
    
        
    //LOG_INF("Starting UART transmission after reaching max flash cycles (%d)", FLASH_MAX_CYCLES);

    //int attempt = 0;
    int err;
    pause_scan();
    
    // Update flash parameters to store updated flash wr count variable:
    if(uart_retry_count == 1)
    {
      flash_params_store();
      k_sleep(K_MSEC(20));
    }
    
    if (uart_retry_count < UART_RETRY_ATTEMPTS) {
        //LOG_INF("UART transmission attempt %d/%d", uart_retry_count + 1, UART_RETRY_ATTEMPTS);

        // 1. Send start frame and wait for ACK
        err = uart_send_start_frame();
       // attempt++;
        uart_retry_count++;
        uart_response_timer_start();
        memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
      
    }

    //resume_scan();
}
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
            current_log_index_ram = 0;
            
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
    
    current_log_index_ram = 0;
    
    //LOG_INF("Initialized new flash params");
    
    // Store new parameters
    return flash_params_store();
}


static int flash_params_store(void) {
    uint8_t write_buf[sizeof(struct flash_params)];
    memcpy(write_buf, &flash_state, sizeof(flash_state));
    
    // Erase parameter page first
    int err = flash_erase(flash_dev, FLASH_PARAM_ADDR, FLASH_PAGE_SIZE);
    if (err) {
        LOG_ERR("Failed to erase param page: %d", err);
        return err;
    }
    
    k_sleep(K_MSEC(200));
    
    // Write parameters (excluding RAM-only current_log_index)
    err = flash_write(flash_dev, FLASH_PARAM_ADDR, write_buf, sizeof(write_buf));
    if (err) {
        LOG_ERR("Failed to write params: %d", err);
        return err;
    }
    
   // LOG_INF("Flash PARAMS Updated as: next write addr=0x%08X, next read addr=0x%08X, flash wr cycle count=%d",
        //   flash_state.flash_logstorage_next_addr, flash_state.flashlog_read_addr, flash_state.flash_datalog_write_count);
    return 0;
}

/* UART ACK Handling */
static int uart_wait_for_ack(void) {
    uint8_t rx_byte;
    int64_t timeout = k_uptime_get() + 1000; // 1 second timeout
    
    while (k_uptime_get() < timeout) {
        if (uart_poll_in(uart_dev, &rx_byte) == 0) {
            if (rx_byte == UART_DATASEND_ACK ) {
               // LOG_INF("ACK received");
                return 0;
            } else if (rx_byte == UART_DATASEND_NACK ) {
                //LOG_INF("NACK received");
                return -EIO;
            }
        }
        k_sleep(K_MSEC(10));
    }
    
    //LOG_INF("ACK timeout");
    return -ETIMEDOUT;
}

static int uart_send_stored_logs(void)
{
    int err;
    uint8_t read_buf[LOG_SIZE];
    uint32_t current_addr = flash_state.flashlog_read_addr;
    int logs_sent = 0;
    
    //LOG_INF("Starting UART transmission of stored logs from 0x%08X", current_addr);
    
    // Read and send logs
    //while (current_addr < flash_state.flash_logstorage_next_addr) {
    if(current_addr < flash_state.flash_logstorage_next_addr) {
       // LOG_INF("Reading log from address: 0x%08X", current_addr);
        for(int i=0;i<10;i++)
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
           // k_busy_wait(10); // Small delay between bytes
           if(i < 7)
           {
              LOG_INF(" UART SEND : %02x",read_buf[i]);
           }
        }
       // k_busy_wait(500);
        k_msleep(500);
        
       // LOG_INF("Successfully sent log from 0x%08X", current_addr);
        logs_sent++;
        
        // Update read pointer
        flash_state.flashlog_read_addr = current_addr + LOG_SIZE;
        current_addr = flash_state.flashlog_read_addr;
       }
    }
    
    
    //LOG_INF("Successfully sent %d logs via UART", logs_sent);
    flash_params_store();
    k_sleep(K_MSEC(20));

    // After sending all logs, wait for the 5-byte epoch response
    uart_expected_length = 5;
    uart_response_received = false;
    uart_response_type = UART_RESPONSE_NONE;
    memset(uart_response_data, 0, sizeof(uart_response_data));
    
    // Wait for response with timeout
   /* 8 sep int64_t timeout = k_uptime_get() + 5000; // 5 second timeout for epoch response
    
    while (k_uptime_get() < timeout && !uart_response_received) {
        k_sleep(K_MSEC(10));
    }
    
    if (!uart_response_received) {
        LOG_ERR("Epoch response timeout after sending logs");
        return -ETIMEDOUT;
    }
    
    if (uart_response_type == UART_RESPONSE_EPOCH_ACK) {
        LOG_INF("Successfully received epoch time from STM32");
        return 0;
    } else {
        LOG_ERR("Failed to receive valid epoch response");
        return -EIO;
    }*/
   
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

static int flash_write_buffered_logs(void) {
    if (current_log_index_ram < LOGS_PER_WRITE) {
       // LOG_INF("Not enough logs to write (%d/%d)", 
          //     current_log_index_ram, LOGS_PER_WRITE);
        return 0;
    }

     if (flash_state.flash_logstorage_next_addr  > FLASH_END_ADDR)        
    {
       //LOG_WRN("Flash memory reached end, wrapping to base 0x%08X", FLASH_BASE_ADDR);
       // *************** 16 sep 25, added for flash erase retry*****
       erase_flash_pages();
        
       //********************************************************** 
       
    }
   // LOG_INF("Writing %d logs to flash at 0x%08X", LOGS_PER_WRITE, flash_state.flash_logstorage_next_addr);

    for (int i = 0; i < LOGS_PER_WRITE; i++) {
        uint32_t write_addr = flash_state.flash_logstorage_next_addr + (i * LOG_SIZE);


		
	 
	 // Debug: print first few bytes of the log
	 //LOG_INF("Log %d data: %02X %02X %02X %02X ...", i,
			//log_buffer[i][0], log_buffer[i][1], log_buffer[i][2], log_buffer[i][3]);
	 
         err = flash_write(flash_dev, write_addr, log_buffer[i], LOG_SIZE);
        if (err != 0) 
        {
              // 16 sep 2025, added for flash write retry in case of fail to write in previous attempt **************
           err = flash_write(flash_dev, write_addr, log_buffer[i], LOG_SIZE);
           if(err != 0)
           {
              err = flash_write(flash_dev, write_addr, log_buffer[i], LOG_SIZE);
              if(err != 0)
              {
                // LOG_INF(" Flash Write Fails after 3 Retries...");
                 return err;
              }
           }
           // LOG_INF("Failed to write log %d: %d", i, err);
           
        }
        else if(err == 0)
        {
          // LOG_INF("Writing log %d to 0x%08X Success, first byte: 0x%02X", 
			//i, write_addr, log_buffer[i][0]);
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

    // ✅ Advance pointer & cycle count
    flash_state.flash_logstorage_next_addr += TOTAL_LOG_SIZE;
    flash_state.flash_datalog_write_count++;
  //  flash_state.current_log_index = 0;
      // Reset RAM-only index (volatile)
      current_log_index_ram = 0;

    memset(log_buffer, 0, sizeof(log_buffer));

    err = flash_params_store();
    if (err) {
      //  LOG_ERR("Failed to store flash params: %d", err);
		 /*err = resume_scan();
		if (err) {
			LOG_ERR("Failed to stop scanning (err %d)", err);
		} else {
			LOG_INF("Scan stopped successfully");
		}*/
        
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
}

/* Process Incoming Data */
static void process_complete_data(const uint8_t *data, size_t len) {
    /*// Always process data regardless of cycle count
    // Check if buffer is full and needs to be written to flash FIRST
    if (current_log_index_ram >= LOGS_PER_WRITE) {
        LOG_INF("Buffer full! Writing to flash");
        flash_write_buffered_logs();
    }*/
    
    // Now safely store the data
    if (current_log_index_ram < LOGS_PER_WRITE) {
        if(data[0] == CMP_VALID_DATA_BYTE)
        {
          memcpy(log_buffer[current_log_index_ram], data, len);
          current_log_index_ram++;
        
          /*LOG_INF("Stored log %d/%d in cycle %d", 
               current_log_index_ram, LOGS_PER_WRITE,
               flash_state.flash_datalog_write_count + 1);*/
        
        }
    }

    // Always process data regardless of cycle count
    // Check if buffer is full and needs to be written to flash FIRST
    if (current_log_index_ram >= LOGS_PER_WRITE) {
       // LOG_INF("Buffer full! Writing to flash");
        flash_write_buffered_logs();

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
            flash_write_buffered_logs();

        }
        //**********************************************************************************
    }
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
    current_log_index_ram = 0;
    
    LOG_INF("Flash system ready, current log index: %d", current_log_index_ram);
}
 
 
 /* UART Functions */
 struct uart_data_t {
	 void *fifo_reserved;
	 uint8_t data[UART_BUF_SIZE];
	 uint16_t len;
 };
 
 /* 22 sep 25 commented to resolve runtime rx buff allocation issue
 static void uart_cb_handler(const struct device *dev, struct uart_event *evt, void *user_data) {
    static size_t aborted_len;
    struct uart_data_t *buf;
    static uint8_t *aborted_buf;
    static bool disable_req;

    switch (evt->type) {
    case UART_RX_RDY:
        LOG_INF("UART_RX_RDY");
        uart_response_timer_stop();
        buf = CONTAINER_OF(evt->data.rx.buf, struct uart_data_t, data[0]);
        buf->len += evt->data.rx.len;

        // Process each received byte for epoch data
        for (int i = 0; i < evt->data.rx.len; i++) {
           // handle_uart_epoch_reception(evt->data.rx.buf[i]);
           // handle_uart_response(evt->data.rx.buf[i]);  // ADD THIS LINE
           // 15 sep 25 added for testing, remove it later,
         uart_repsonse_data_varify[i] = evt->data.rx.buf[i];
         LOG_INF(" UART RESPONSE : %02x",evt->data.rx.buf[i]);
        }

        chk_data_epoch_ack_flag_set();

        if (disable_req) {
            return;
        }

        if ((evt->data.rx.buf[buf->len - 1] == '\n') ||
            (evt->data.rx.buf[buf->len - 1] == '\r')) {
            disable_req = true;
            uart_rx_disable(uart_dev);
        }
        break;

    case UART_TX_DONE:
        LOG_INF("*** UART_TX_DONE ***");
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

        k_free(buf);

        buf = k_fifo_get(&fifo_uart_tx_data, K_NO_WAIT);
        if (!buf) {
            return;
        }

        if (uart_tx(uart_dev, buf->data, buf->len, SYS_FOREVER_MS)) {
            LOG_INF("Failed to send data over UART");
        }
        break;

    case UART_RX_DISABLED:
        LOG_INF("UART_RX_DISABLED");
        disable_req = false;

        buf = k_malloc(sizeof(*buf));
        if (buf) {
            buf->len = 0;
        } else {
           LOG_INF("1. Not able to allocate UART receive buffer");
           
        }

        uart_rx_enable(uart_dev, buf->data, sizeof(buf->data), UART_RX_TIMEOUT);
        break;

    case UART_RX_BUF_REQUEST:
        LOG_INF("UART_RX_BUF_REQUEST");
        buf = k_malloc(sizeof(*buf));
        if (buf) {
            buf->len = 0;
            uart_rx_buf_rsp(uart_dev, buf->data, sizeof(buf->data));
        } else {
            LOG_INF(" 2. Not able to allocate UART receive buffer");
        }
        break;

    case UART_RX_BUF_RELEASED:
        LOG_INF("UART_RX_BUF_RELEASED");
        buf = CONTAINER_OF(evt->data.rx_buf.buf, struct uart_data_t, data[0]);
     // Process any remaining data in the buffer for responses
    

        if (buf->len > 0) {
            k_fifo_put(&fifo_uart_rx_data, buf);
        } else {
            k_free(buf);
        }
        break;

    case UART_TX_ABORTED:
        LOG_INF("UART_TX_ABORTED");
        if (!aborted_buf) {
            aborted_buf = (uint8_t *)evt->data.tx.buf;
        }

        aborted_len += evt->data.tx.len;
        buf = CONTAINER_OF(aborted_buf, struct uart_data_t, data[0]);

        uart_tx(uart_dev, &buf->data[aborted_len],
              buf->len - aborted_len, SYS_FOREVER_MS);
        break;

    default:
        break;
    }
}
 
 static void uart_work_handler(struct k_work *item) {
	 struct uart_data_t *buf;
 
	 buf = k_malloc(sizeof(*buf)); 
	 if (buf) {
		 buf->len = 0;
	 } else {
		 LOG_INF(" 3. Not able to allocate UART receive buffer");
		 k_work_reschedule(&uart_work, UART_WAIT_FOR_BUF_DELAY);
		 return;
	 }
 
	 uart_rx_enable(uart_dev, buf->data, sizeof(buf->data), UART_RX_TIMEOUT);
 }
 
 static int uart_init(void) {
	 int err;
	 struct uart_data_t *rx;
 
	 if (!device_is_ready(uart_dev)) {
		 LOG_ERR("UART device not ready");
		 return -ENODEV;
	 }
 
	 rx = k_malloc(sizeof(*rx));
	 if (rx) {
		 rx->len = 0;
	 } else {
		 return -ENOMEM;
	 }
 
	 k_work_init_delayable(&uart_work, uart_work_handler);
 
	 err = uart_callback_set(uart_dev, uart_cb_handler, NULL);
	 if (err) {
		 return err;
	 }
 
	 return uart_rx_enable(uart_dev, rx->data, sizeof(rx->data), UART_RX_TIMEOUT);
 }
 */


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

        buf = CONTAINER_OF(evt->data.rx.buf, struct uart_data_t, data[0]);
        buf->len = off + add; // total bytes now in rx_a 

        // Process only the new bytes 
        for (size_t i = 0; i < add; i++) {
            //uint8_t b = evt->data.rx.buf[off + i];
            uart_repsonse_data_varify[i] = evt->data.rx.buf[i];
            //LOG_INF(" UART RESPONSE : %02x",evt->data.rx.buf[i]);
            //LOG_INF(" UART RX DATA - Global Buff : %02x",uart_repsonse_data_varify[i]);
             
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
    struct bt_scan_filter_match *filter_match,
    bool connectable) {
char addr[BT_ADDR_LE_STR_LEN];

bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));

//LOG_INF("Filters matched. Address: %s connectable: %d RSSI: %d",
//addr, connectable, device_info->recv_info->rssi);

// added for RTC tim printing
print_current_time();

}


 static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
   // LOG_WRN("Connecting failed");

}


 static void scan_connecting(struct bt_scan_device_info *device_info,
				   struct bt_conn *conn) {
	 default_conn = bt_conn_ref(conn);
 }
 
 

 
 /* MTU Exchange */
 static void exchange_func(struct bt_conn *conn, uint8_t err, 
						  struct bt_gatt_exchange_params *params) {
	 if (!err) {
		 uint16_t mtu = bt_gatt_get_mtu(conn);
		 //LOG_INF("Negotiated MTU size is: %d", mtu);
	 } else {
		 //LOG_WRN("MTU exchange failed (err %" PRIu8 ")", err);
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
		// resume_scan();
		 epoch_send_in_progress = false;
		 return;
	 }
 
	 // Convert to Unix epoch (seconds since 1970)
	 struct tm tm_time = {
		 .tm_year = current_time.tm_year - 1900,  // Years since 1900
		 .tm_mon  = current_time.tm_mon - 1,     // 0-11
		 .tm_mday = current_time.tm_mday,
		 .tm_hour = current_time.tm_hour,
		 .tm_min  = current_time.tm_min,
		 .tm_sec  = current_time.tm_sec
	 };
	 time_t epoch_time = mktime(&tm_time);
	 uint32_t epoch_32bit = (uint32_t)epoch_time;
     uint8_t send_epoch_buff[] = {0xAB,  epoch_32bit>> 24, epoch_32bit>> 16, epoch_32bit>> 8, epoch_32bit};
 
	 LOG_INF("Current epoch time: %lu", epoch_32bit);
    
     
 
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
	 }

	// resume_scan();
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
    process_complete_data(full_data, TOTAL_FRAMES * FRAME_SIZE);

    /* Send epoch time to peripheral (if still connected) */
    if (default_conn) {
        print_current_time_t(default_conn);
    } else {
        //LOG_WRN("No valid connection for epoch send");
    }
}
 

static uint8_t custom_uart_notify(struct bt_conn *conn,
	struct bt_gatt_subscribe_params *params,
	const void *data, uint16_t len) {
	char addr[BT_ADDR_LE_STR_LEN];
	static uint8_t frame_checksum = 0;
	static uint32_t total_bytes_received = 0;

	if (conn) {
		bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	}

	/*LOG_DBG("Notification details:");
	LOG_DBG("- Handle: 0x%04x", params->value_handle);
	LOG_DBG("- Length: %u bytes", len);*/

	if (!data) {
		/*LOG_INF("Unsubscribed or notification ended");
		LOG_INF("Total frames received: %d/%d", received_frames, TOTAL_FRAMES);
		LOG_INF("Total bytes processed: %u", total_bytes_received);*/
		received_frames = 0;
		total_bytes_received = 0;
		frame_checksum = 0;
		return BT_GATT_ITER_CONTINUE;
	}

	if (len != FRAME_SIZE) {
		//LOG_ERR("Invalid frame size: %d (expected %d)", len, FRAME_SIZE);
		return BT_GATT_ITER_CONTINUE;
	}

	if (received_frames >= TOTAL_FRAMES) {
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

	/*LOG_INF("Frame %d/%d received (checksum: 0x%02x)", 
		   received_frames, TOTAL_FRAMES, current_checksum);*/

	if (received_frames == TOTAL_FRAMES) {
		LOG_INF("********************************* All %d frames received (%u bytes total) ***************************", 
			   TOTAL_FRAMES, total_bytes_received);
		//LOG_INF("Total checksum: 0x%02x", frame_checksum);
		
	   //process_complete_data(full_data, TOTAL_FRAMES * FRAME_SIZE);
        print_current_time_t(conn);    // Write epoch to the tag
		received_frames = 0;
		total_bytes_received = 0;
		frame_checksum = 0;
        data_non_empty_check = true;
	}

	return BT_GATT_ITER_CONTINUE;
}
 
 static int bt_custom_subscribe_receive(struct bt_custom_client *custom) {
	 static struct bt_gatt_subscribe_params subscribe_params;
 
	 if (!custom || !custom->conn || !custom->value_handle || !custom->cccd_handle) {
		 //LOG_ERR("Invalid custom client parameters");
		 return -EINVAL;
	 }
 
	 memset(&subscribe_params, 0, sizeof(subscribe_params));
	 subscribe_params.value_handle = custom->value_handle;
	 subscribe_params.ccc_handle = custom->cccd_handle;
	 subscribe_params.notify = custom_uart_notify;
	 subscribe_params.value = BT_GATT_CCC_NOTIFY;
	 int err = bt_gatt_subscribe(custom->conn, &subscribe_params);
	 if (err) {
		 //LOG_ERR("Subscription failed: %d", err);
		 return err;
	 }
 
	 /*LOG_INF("Subscribed to value handle: 0x%04x", custom->value_handle);
	 LOG_INF("CCCD handle (for subscription): 0x%04x", custom->cccd_handle);*/
	 return 0;
 }
 
 static uint8_t discover_func(struct bt_conn *conn,
	 const struct bt_gatt_attr *attr,
	 struct bt_gatt_discover_params *params) 
 {
	 int err;
	 char uuid_str[BT_UUID_STR_LEN];
	 
	 
	 if (!attr) {
		//LOG_INF("Discovery complete in discover function");

		// Assign discovered handles to your client structure
		my_custom_client.conn = conn;
		my_custom_client.value_handle = my_char_handle;   // Set during characteristic discovery
		my_custom_client.cccd_handle  = my_cccd_handle;   // Set during descriptor discovery

		//send_write_request(conn,my_cccd_handle); // as per NCS documentation, no need to manul write request to enable notification, will be manage while sunscribing.
		
		if (bt_custom_subscribe_receive(&my_custom_client)) {
			//LOG_INF("Subscription to custom characteristic failed");
		}

		return BT_GATT_ITER_STOP;
	}

	//LOG_INF("[ATTRIBUTE] handle 0x%04x, uuid type 0x%x", attr->handle, attr->uuid->type);

	if (params->type == BT_GATT_DISCOVER_PRIMARY) {
		struct bt_gatt_service_val *svc = (struct bt_gatt_service_val *)attr->user_data;
		//LOG_INF("Found service, start_handle: 0x%04x, end_handle: 0x%04x", attr->handle, svc->end_handle);

		discover_params.uuid = NULL; // Discover all characteristics
		discover_params.start_handle = attr->handle + 1;
		discover_params.end_handle = svc->end_handle;
		discover_params.type = BT_GATT_DISCOVER_CHARACTERISTIC;
		discover_params.func = discover_func;

		err = bt_gatt_discover(conn, &discover_params);
		if (err) {
			//LOG_INF("Characteristic discovery failed (err %d)", err);
		}
		return BT_GATT_ITER_STOP;

	} else if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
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
			//LOG_INF("Descriptor discovery failed (err %d)", err);
		}
		return BT_GATT_ITER_STOP;

	} else if (params->type == BT_GATT_DISCOVER_DESCRIPTOR) {
		// Check if this is the CCCD
		if (bt_uuid_cmp(attr->uuid, BT_UUID_GATT_CCC) == 0) {
			my_cccd_handle = attr->handle;
			//LOG_INF("CCCD handle: 0x%04x", my_cccd_handle);
		}
		// Continue to next attribute if needed
	}

	return BT_GATT_ITER_CONTINUE;
 }
 
 static int start_discovery(struct bt_conn *conn) {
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
		 //LOG_ERR("Custom service discovery failed (err %d)", err);
		 return err;
	 }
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
 
 void on_connected(struct bt_conn *conn, uint8_t err) {
    scan_paused = true; 
    memset(&full_data,0,sizeof(full_data));
	 char addr[BT_ADDR_LE_STR_LEN];
	 bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
 
	 if (err) {
		 /*LOG_INF("Failed to connect to %s, 0x%02x %s\n", addr, err,
			 bt_hci_err_to_str(err));*/
 
		 if (default_conn == conn) {
			 bt_conn_unref(default_conn);
			 default_conn = NULL;
		 }
 
		 const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);
		 if (addr_ptr && bt_addr_le_cmp(addr_ptr, &last_connected_addr) == 0) {
			 connection_attempts++;
		 } else {
			 bt_addr_le_copy(&last_connected_addr, addr_ptr);
			 connection_attempts = 1;
		 }
 
		 if (connection_attempts >= MAX_CONNECTION_ATTEMPTS) {
			 /*LOG_WRN("Max connection attempts (%d) reached for %s - giving up",
					MAX_CONNECTION_ATTEMPTS, addr);*/
			 connection_attempts = 0;
			 k_sleep(K_MSEC(5000)); // Wait longer before retrying
		 }
 
		 k_sleep(K_MSEC(1000));
		 int scan_err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
		 if (scan_err) {
			 //LOG_ERR("Scanning failed to start (err %d)", scan_err);
		 }
		 return;
	 }
 
	 // Connection successful - reset counter
	 connection_attempts = 0;
	 count = 0;
	 memset(globalupper, 0, sizeof(globalupper));
	 globalupper_index = 0;
 
	 //LOG_INF("Connected: %s", addr);
 
	 static struct bt_gatt_exchange_params exchange_params;
	 exchange_params.func = exchange_func;
	 err = bt_gatt_exchange_mtu(conn, &exchange_params);
	 if (err) {
		 //LOG_WRN("MTU exchange failed (err %d)", err);
	 }
 
	 start_discovery(conn);
 }

 
 static void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    char addr_str[BT_ADDR_LE_STR_LEN];  // Renamed to avoid conflict
    bt_addr_le_to_str(bt_conn_get_dst(conn), addr_str, sizeof(addr_str));

    //LOG_INF("Disconnected: %s (reason 0x%02x)\n", addr_str, reason);

    // Reset state and clean up
    received_frames = 0;
    my_char_handle = 0;
    my_cccd_handle = 0;

    if (default_conn != conn) {
        return;
    }
    
    // Store the last connected address
    const bt_addr_le_t *addr_ptr = bt_conn_get_dst(conn);  // Renamed
    if (addr_ptr) {
        bt_addr_le_copy(&last_connected_addr, addr_ptr);
    }
    
    bt_conn_unref(default_conn);
    default_conn = NULL;

    ble_data_ready_flag = true;
   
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
	 //LOG_INF("Pairing completed: %s, bonded: %d", addr, bonded);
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
		//LOG_INF("Device BLE MAC address: %s\n", addr_str);
		//printk("Device BLE MAC address: %s\n", addr_str);
	}


 int main(void)
 {
	 int err;
	// print_ble_mac_address();

   /* gpio_pin_configure_dt(&pdn_gpio, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&tx_en_gpio, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&rx_en_gpio, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&ant_sel_gpio, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&mode_gpio, GPIO_OUTPUT_LOW);
    gpio_pin_configure_dt(&xtal_1, GPIO_DISCONNECTED);
    gpio_pin_configure_dt(&xtal_2, GPIO_DISCONNECTED);
 
	 // Disconnect input buffers
	 //gpio_pin_configure_dt(&xtal_1, GPIO_DISCONNECTED);
	 //gpio_pin_configure_dt(&xtal_2, GPIO_DISCONNECTED);
 
	 
      // Power up FEM
 gpio_pin_set_dt(&pdn_gpio, 1);
 k_busy_wait(18); // PDN settle time in microseconds (spec: 17.5us, SDK: 18us)
 
 // Set gain and other controls before enabling TX
 gpio_pin_set_dt(&tx_en_gpio, 0);
 gpio_pin_set_dt(&ant_sel_gpio, 1);
 gpio_pin_set_dt(&mode_gpio, 0);
 
// Configure CS pin
gpio_pin_configure(cs_gpio_dev, CS_PIN, GPIO_OUTPUT_HIGH);

// Set gain for 20 dBm
nrf21540_write_reg(0x00, 0x9B);
k_busy_wait(10); // Short wait for SPI write to complete
uint8_t reg_value = nrf21540_read_reg(0x00);
LOG_INF("Current CONFREG0 value: 0x%02X", reg_value);
k_msleep(1000);

nrf21540_write_reg(0x00, 0x50);
k_busy_wait(10); // Short wait for SPI write to complete
reg_value = nrf21540_read_reg(0x00);
LOG_INF("Current CONFREG0 value: 0x%02X", reg_value);

// Enable RX after gain is set
gpio_pin_set_dt(&rx_en_gpio, 1);
k_busy_wait(26); //     

*/
 
	 err = bt_conn_auth_cb_register(&conn_auth_callbacks);
	 if (err) {
		 //LOG_ERR("Failed to register authorization callbacks.");
		 return 0;
	 }
 
	 err = bt_conn_auth_info_cb_register(&conn_auth_info_callbacks);
	 if (err) {
		// LOG_INF("Failed to register authorization info callbacks.\n");
		// LOG_INF("Failed to register authorization info callbacks.\n");
		 return 0;
	 }
 
	 err = bt_enable(NULL);
	 if (err) {
		 //LOG_ERR("Bluetooth init failed (err %d)", err);
		 return 0;
	 }
	 LOG_INF("Bluetooth initialized");
 
	 if (IS_ENABLED(CONFIG_SETTINGS)) {
		 settings_load();
	 }


     init_rtc_calender();
	 flash_init();
    // Update/assign variables after RESET
    read_flash_params();
        // Now you can use these global variables anywhere:
      //  LOG_INF("Global flash vars: NEXT_ADDR=0x%08X, READ_ADDR=0x%08X, FS WR COUNT=%d",
           // flash_logstorage_next_addr, flashlog_read_addr, flash_datalog_write_count);
	 
     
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
 
	//LOG_INF("Starting Bluetooth Central UART example\n");
 
	// LOG_INF("Starting Bluetooth Central UART example\n");
	print_ble_mac_address();

    app_timers_init();
 
	 err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
	 if (err) {
		 LOG_ERR("Scanning failed to start (err %d)", err);
		 return 0;
	 }
 
	 LOG_INF("Scanning successfully started");

	 //8 sep epoch_reception_in_progress = false;

	 
	 // Request epoch from STM32 on startup (optional)
	 //8 sep k_sleep(K_MSEC(2000));  // Wait for STM32 to be ready
	// request_epoch_from_stm32();
     for (;;) {
             // Feed watchdog regularly
             feed_watchdog();

        // Process UART data
       /* 8 sep struct uart_data_t *buf = k_fifo_get(&fifo_uart_rx_data, K_NO_WAIT);
        if (buf && default_conn) {
            bt_nus_client_send(&nus_client, buf->data, buf->len);
            k_free(buf);
        }*/

    
        if(ble_data_ready_flag == true)
        {
            ble_data_ready_flag = false;       
           
            uint16_t print_packet_count = ((full_data[13] << 8) | full_data[14]);  
           // LOG_INF(" full_data[13] : 0x%02x and full_data[14] : 0x%02x",full_data[13],full_data[14]);
            LOG_INF("DEVICE NAME : %c%c%c%c%c%c%c%c%c PACKET COUNTER : %d",full_data[1],full_data[2],full_data[3],full_data[4],full_data[5],full_data[6],full_data[7],full_data[8],full_data[9],print_packet_count);
            LOG_INF("###########################################################################################################################################################");
            LOG_INF("Content of Full buffer:");
           /* for(int i=1;i<=21;i++){
                LOG_INF("%c",full_data[i]);
                k_msleep(10);
            }*/
           /* for(int i=1;i<=21;i++){
                printk("%x\t",full_data[i]);
                k_msleep(10);
            }*/
           // printk("\n");

            LOG_INF("%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x\t%x",full_data[1],full_data[2],full_data[3],full_data[4],full_data[5],full_data[6],full_data[7],full_data[8],full_data[9],full_data[10],full_data[11],full_data[12],full_data[13],full_data[14],full_data[15],full_data[16],full_data[17],full_data[18],full_data[19],full_data[20],full_data[21]);
            LOG_INF("#######################################################################################################################");
            uint32_t epoch_from_sensor_tag = ((full_data[15] << 24) | (full_data[16]<<16) | (full_data[17] << 8) | full_data[18]);
            LOG_INF(" *********** EPOCH BYTES FROM TAG : %d",epoch_from_sensor_tag);
            if(data_non_empty_check == true)
            {
               data_non_empty_check = false;
               process_complete_data(full_data, TOTAL_FRAMES * FRAME_SIZE);  // check flash write for data logging.
            }
            err = resume_scan();
	        if (err) {
		     //LOG_ERR("Failed to start scanning after disconnect (err %d)", err);
	        } else {
		    // LOG_INF("Scan stARTED successfully after disconnect");
	        }
        }

        // Handle UART data transmission when flash cycles complete
        handle_uart_start_frame_send();

        if(uart_datalogs_send_ack_flag == true)
        {
           uart_datalogs_send_ack_flag = false; 
           //uart_response_timer_stop();
           pause_scan();

           // ************************** 15 sep 25 added for testing, remove it later
           for(int i=0;i<7;i++)
           {
              //LOG_INF("\n UART RESP : %02x",uart_repsonse_data_varify[i]);
              k_busy_wait(2);
           }
           memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
           //******************************************************************** 
            uart_send_stored_logs();
              //  LOG_INF("UART data successfully transmitted"); 
                uart_datalogs_send_succ_flag = true;   
               // uart_retry_count = 0; 
               uart_response_timer_start();                        
              //  resume_scan();
               // LOG_INF(" Scan Resume after UART DATA TX...");
             
        }

        
         if(uart_busy_flag == true)
         {
            uart_busy_flag = false;
           // uart_response_timer_stop();

            // ************************** 15 sep 25 added for testing, remove it later
           for(int i=0;i<7;i++)
           {
             // LOG_INF("\n UART RESP : %02x",uart_repsonse_data_varify[i]);
              k_busy_wait(2);
           }
           memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
           //******************************************************************** 

            if(uart_retry_count < UART_RETRY_ATTEMPTS)
            {
               if((uart_retry_timer_started == false) && (flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr))
               {
                 app_uart_retry_timer_start();
                // LOG_INF(" UART RETRY TMR start after busy flag");
               }
            }
            resume_scan();
            //LOG_INF("\n SCAN START AFTER UART BUSY CHECK...");
         }


        if(uart_response_timeout_flag == true)
        {
            //LOG_INF(" UART rsp. timeout, starting retry timer");
            uart_response_timeout_flag = false;
            if(uart_retry_count < UART_RETRY_ATTEMPTS)
            {
               if((uart_retry_timer_started == false) && (flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr))
               {
                 app_uart_retry_timer_start();
                 //LOG_INF(" UART RETRY TMR start after timer timeout flag");
               }
            }
            resume_scan();
        }


       //uncomment it later 16 sep 26 
        if(check_uart_txdata_flag == true)
        {
            check_uart_txdata_flag = false;
             if(scan_paused == false)
             {
                pause_scan();
             }
            
            if(flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr)
            {
               uart_response_timer_stop();
                uart_send_stored_logs(); 
                uart_response_timer_start();
            }
            else
            { 
              resume_scan();
            }
        }

        
        // Check UART Response as Garabge or not?
         if(set_uart_garbage_response_flag == true)
         {
           // resume_scan();  // Commented to resolve UART garbage RX data received issue, 
           //need to test and debug for direct scan start condition  added below.
           set_uart_garbage_response_flag = false;
           memset(&uart_repsonse_data_varify,0,sizeof(uart_repsonse_data_varify));
           
           if(uart_retry_count < UART_RETRY_ATTEMPTS)
            {
               if((uart_retry_timer_started == false) && (flash_state.flashlog_read_addr < flash_state.flash_logstorage_next_addr))
               {
                 app_uart_retry_timer_start();
                 //LOG_INF(" UART RETRY TMR start after garage response flag");
               }
            }

           err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
           if(err == 0)
           {
             // LOG_INF(" Scan Start Succ. after UART garbage data RX...");
           }
           else
           {
              //LOG_INF(" Scan Start fails after UART garbage data RX...");
           }
        }
            

        check_system_reset();

        k_sleep(K_MSEC(100));
    }
 }
 


 // nrf21540 documentation link : https://docs.nordicsemi.com/bundle/ncs-3.1.0/page/nrfxlib/mpsl/README.html#mpsl
 // last updated code : 26th SEP 2025, 12:35 PM  ***********


 // Implementation need to done:
 /*
 1] commented  flash_params_init(); from flash_init();
 2] Test for UART retry.
 3] Need to test flash read back for rd/wr/count store address after reset.
 4] Added condition if(data[0] == CMP_VALID_DATA_BYTE) for inavlid data storage in local buffer, need to test
 5] Updated epoch write buffer start as: buffer must start with 0xAB followed by epoch 4 byte
 */