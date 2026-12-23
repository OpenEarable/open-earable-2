#include <cassert>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <new>
#include "BQ25120a.h"
#include "battery_profile.h"
#include <zephyr/logging/log.h>

const device fake_device{};
std::atomic<uint64_t> clock_us{0};
bool cd_high=true,usb_power=true,lsctrl_high=true;
static uint8_t regs[256];
static int ldo_reads=0;
static constexpr int ls_3_3=3;
static int pm_device_runtime_enable(int) {return 0;}
static int fail_read=-1,fail_write=-1,drop_write=-1;
int i2c_burst_read(const device *,uint16_t addr,uint8_t reg,uint8_t *data,uint32_t len) {
    if(addr==0x68 || addr==0x69) {
        if(clock_us<10000 || addr!=0x69)return -EIO;
        data[0]=0xd1;return 0;
    }
    if(reg==7) ++ldo_reads;
    if(reg==fail_read)return -EIO;
    std::memcpy(data,regs+reg,len);
    // Hardware observation: a read of 0x07 consumes the adjacent wake flags,
    // even if the master receives only one byte. A two-byte read captures them.
    if (reg <= 8 && reg + len >= 8) { regs[8] &= ~3; regs[0] &= ~0x10; }
    if (reg == 0) regs[0] &= ~0x10;
    return 0;
}
int i2c_burst_write(const device *,uint16_t,uint8_t reg,const uint8_t *data,uint32_t len) {
    if(reg==fail_write)return -EIO;
    if(reg!=drop_write) {
        if(reg==7 && len==1 && (lsctrl_high || (regs[7]&0x80))) {
            // Voltage bits are locked while either enable path is active.
            regs[7]=(data[0]&~0x7c)|(regs[7]&0x7c);
        } else std::memcpy(regs+reg,data,len);
    }
    return 0;
}

static std::mutex signals;
static std::condition_variable cv;
static bool pause_worker=false,worker_at_voltage=false,release_worker=false;
static bool configuration_entered=false,release_configuration=false,block_configuration=false;
static int reboots=0;
struct k_work {};
struct k_work_delayable {};
struct k_timer {int64_t deadline=-1;};
static int64_t k_uptime_get(){return clock_us.load()/1000;}
static void k_timer_start(k_timer *t,int64_t delay,int){t->deadline=k_uptime_get()+delay;}
static void k_timer_stop(k_timer *t){t->deadline=-1;}
#define K_MSEC(x) (x)
static struct {uint32_t GPREGRET[2];} retained,*NRF_POWER=&retained;
static bool vbus_present=false;
static int64_t vbus_removed_at=-1;
enum {NRF_USBREGULATOR,NRF_USBREG_STATUS_VBUSDETECT_MASK=1};
static int nrf_usbreg_status_get(int){
    if(vbus_removed_at>=0 && k_uptime_get()>=vbus_removed_at)vbus_present=false;
    return vbus_present;
}
#define K_SECONDS(x) (x)
#define K_NO_WAIT 0
#define CONFIG_BATTERY_CHARGE_CONTROLLER_FAST_INTERVAL_SECONDS 1
#define CONFIG_BATTERY_CHARGE_CONTROLLER_NORMAL_INTERVAL_SECONDS 10
static bool battery_update_pending=false;
static int shutdown_requests=0,charge_cancellations=0,scheduled_delay=-1;
static int k_work_submit(k_work *) {battery_update_pending=true;return 0;}
static int k_work_schedule(k_work_delayable *,int delay) {scheduled_delay=delay;return 0;}
static int k_work_reschedule(k_work_delayable *,int);
static int k_work_cancel_delayable(k_work_delayable *) {charge_cancellations++;return 0;}
enum charging_state {DISCHARGING,BATTERY_LOW,BATTERY_CRITICAL,POWER_CONNECTED,
                     CHARGING,PRECHARGING,TRICKLE_CHARGING,FULLY_CHARGED,FAULT};
struct battery_data {uint8_t battery_level;enum charging_state charging_state;};
static battery_data msg{},published_msg{};
static int battery_chan,published=0;
static int zbus_chan_pub(int *,battery_data *value,int) {
    // Battery observers may acquire I2C; publication must release the bus first.
    std::thread reader([]{TWIMLock lock(I2C1);});reader.join();
    published_msg=*value;published++;return 0;
}
struct battery_level_status {uint32_t flags=0,power_state=0;};
struct bat_status {bool valid=true,SYSDWN=false,CHGINH=false,BATTPRES=true,FC=false,FD=false;};
struct gauge_status {bool edv1=false,edv2=false;};
struct op_state {bool valid=true,CFG_UPDATE=false,INITCOMP=true;};
struct PowerManager {
    bool gauge_check_pending=false;
    bool gauge_ready();
    int setup_gauge();
    void configure_3v3(int);
    std::atomic<bool> rail_ready{false},power_on{true},resume_update{false};
    void update_charging(const bat_status &bat,uint8_t control,int fault);
    void check_usb_session();
    void pause_precharge();
    static void precharge_timeout(k_timer *);
    static k_timer precharge_timer;
    std::atomic<bool> usb_removed{false};
    std::atomic<bool> in_startup{true};
    bool first_voltage_pending=true;
    int64_t confirm_zero_at=0;
    int64_t precharge_start=-1;
    int64_t precharge_enabled_since=-1,precharge_enabled_ms=0;
    bool precharging=false,profile_pending=true;
    bool reduced_current = false;
    bool charging_disabled=false;
    battery_settings _battery_settings=battery_profile_for_imu(0x69)->settings;
    std::atomic<uint16_t> last_charging_state{1};
    std::atomic<bool> poll_usb{false};
    charging_state last_charging_msg_state=DISCHARGING;
    int chrg_interval=10;
    static k_work fuel_gauge_work;
    static k_work_delayable charge_ctrl_delayable,power_down_work;
    static void power_good_callback(const device *,gpio_callback *,uint32_t);
    static void battery_controller_work_handler(k_work *);
    static void power_down_work_handler(k_work *);
    int power_down(bool=false,bool=false);
    gpio_dt_spec error_led{&fake_device,6};
    static void charge_ctrl_work_handler(k_work *);
    static void fuel_gauge_work_handler(k_work *);
    void charge_task();
    void configure_charger_for_startup();
    void get_battery_status(battery_level_status &);
    bool check_battery();
    void reboot() {
        // Joining a different bus user detects a lock held across reboot/drain.
        std::thread reader([]{TWIMLock lock(I2C1);});reader.join();reboots++;
    }
} power_manager;
k_work PowerManager::fuel_gauge_work;
k_timer PowerManager::precharge_timer;
k_work_delayable PowerManager::charge_ctrl_delayable,PowerManager::power_down_work;
static int k_work_reschedule(k_work_delayable *work,int delay) {
    if (work==&PowerManager::power_down_work) ++shutdown_requests;
    else scheduled_delay=delay;
    return 0;
}
struct Gauge {
    int wake_result=0;
    int set_wakeup_int(){return wake_result;}
    uint8_t level=70;
    float voltage_value=3.8f, temperature_value=25.0f;
    bool voltage_valid=true,temperature_valid=true;
    bat_status status;
    gauge_status gauge;
    float state_of_charge(){return level;}
    float current_ma=100.0f;
    float current(){return current_ma;}
    float charge_current(){return 100.0f;}
    gauge_status gauging_state(){return gauge;}
    float voltage(bool *valid=nullptr) {
        if (valid) *valid=voltage_valid;
        std::unique_lock<std::mutex> lock(signals);
        if(pause_worker){worker_at_voltage=true;cv.notify_all();cv.wait(lock,[]{return release_worker;});}
        return voltage_value;
    }
    float temperature(bool *valid=nullptr){if(valid)*valid=temperature_valid;return temperature_value;}
    bat_status battery_status(){return status;}
    op_state state;
    op_state operation_state(){return state;}
    int setup_result=0;
    int setup(const battery_settings &) {
        std::unique_lock<std::mutex> lock(signals);
        configuration_entered=true;cv.notify_all();
        if(block_configuration)cv.wait(lock,[]{return release_configuration;});
        return setup_result;
    }
} fuel_gauge;
struct shell {};
static constexpr uint8_t BMI160_CHIP_ID_ADDR=0,BMI160_CHIP_ID=0xd1,BMX160_CHIP_ID=0xd8;
static constexpr uint8_t BMI160_I2C_ADDR_SDO_LOW=0x68,BMI160_I2C_ADDR_SDO_HIGH=0x69;
struct BMX160 {
    TWIM *_i2c=&I2C3;
    uint8_t _addr=0;
    bool _standalone_bmi160=false;
    bool probeAddress(uint8_t,uint8_t *);
    bool detect();
};
// Shutdown side effects. The test stops at the real System OFF or reset call.
#include "boot_charger_status.h"
enum {BT_HCI_ERR_REMOTE_USER_TERM_CONN, BT_CONN_TYPE_ALL, SYS_REBOOT_COLD,
      PM_DEVICE_ACTION_SUSPEND, ls_sd=5, ls_1_8=1, cons=6};
static int stopped_sensors=0, suspended=0, change_usb=-1;
static void stop_sensor_manager(){++stopped_sensors;if(change_usb>=0)usb_power=change_usb;}
static void bt_conn_foreach(int,int,void*){}
static constexpr int bt_disconnect_handler=0;
static void bt_le_adv_stop(){}
static void bt_mgmt_stop_watchdog(){}
static void pm_device_action_run(int dev,int){suspended|=1<<dev;}
static struct {void begin(){} void power_off(){}} led_controller;
static struct {void end(){}} dac;
#define LOG_PANIC() ((void)0)
enum class Shutdown { Off, Reboot };
[[noreturn]] static void sys_poweroff(){throw Shutdown::Off;}
[[noreturn]] static void sys_reboot(int){throw Shutdown::Reboot;}
#include "production_functions.inc"

static void reset() {
    wake_pins=0;stopped_sensors=suspended=0;change_usb=-1;fuel_gauge.wake_result=0;
    battery_controller.~BQ25120a();new(&battery_controller)BQ25120a(&I2C1);
    fail_read=fail_write=drop_write=-1;std::memset(regs,0,sizeof(regs));
    regs[5]=0x8c; // Simulate a retained 4.30 V charger configuration.
    usb_power=true;cd_high=true;lsctrl_high=true;
    assert(battery_controller.begin()==0 && cd_high);
    power_manager.power_on=true;power_manager.charging_disabled=true;
    power_manager.resume_update=false;
    power_manager.first_voltage_pending=true;power_manager.confirm_zero_at=0;
    retained={};vbus_present=false;vbus_removed_at=-1;power_manager.usb_removed=false;
    power_manager.precharge_start=-1;power_manager.precharging=false;
    power_manager.precharge_enabled_since=-1;power_manager.precharge_enabled_ms=0;
    power_manager.profile_pending=true;power_manager.precharge_timer={};
    power_manager.gauge_check_pending=false;power_manager.reduced_current=false;
    fuel_gauge.voltage_valid=fuel_gauge.temperature_valid=true;
    power_manager.rail_ready=false;ldo_reads=0;
    power_manager.last_charging_state=1;
    power_manager.poll_usb=false;power_manager.in_startup=true;scheduled_delay=-1;
    power_manager._battery_settings=battery_profile_for_imu(0x69)->settings;
    fuel_gauge.level=70;fuel_gauge.voltage_value=3.8f;fuel_gauge.temperature_value=25.0f;
    fuel_gauge.current_ma=100.f;
    fuel_gauge.status={};fuel_gauge.gauge={};
    msg={};published_msg={};published=shutdown_requests=charge_cancellations=0;
    battery_update_pending=false;
}
static void configured() {
    battery_controller.setup(power_manager._battery_settings);
}
static void usb_tick() {
    power_manager.charge_task();
    PowerManager::fuel_gauge_work_handler(nullptr);
}
static void startup_zero_tests(uint8_t imu) {
    const auto &settings=battery_profile_for_imu(imu)->settings;
    fuel_gauge.state={};
    for (bool ready : {false,true}) {
        reset();power_manager._battery_settings=settings;
        fuel_gauge.state.INITCOMP=ready;
        fuel_gauge.voltage_value=0;
        power_manager.configure_charger_for_startup();
        assert(!power_manager.check_battery());
        usb_tick(); // The first worker may immediately see the same register.
        assert(cd_high && !battery_controller.session_stopped() && !retained.GPREGRET[0]);
        assert(!power_manager.precharging && power_manager.precharge_start<0);
        clock_us+=1000000;fuel_gauge.voltage_value=2.7f;
        if (!ready) {
            usb_tick();assert(cd_high && !battery_controller.session_stopped());
            fuel_gauge.state.INITCOMP=true;
        }
        usb_tick();
        assert(!cd_high && power_manager.precharging);
        assert(battery_controller.read_termination_control().mAh==settings.i_precharge);
        fuel_gauge.voltage_value=0;usb_tick();
        assert(cd_high && battery_controller.session_stopped());
    }
    reset();power_manager._battery_settings=settings;
    fuel_gauge.voltage_value=0;usb_tick();
    clock_us+=1000000;usb_tick();
    assert(cd_high && battery_controller.session_stopped() && retained.GPREGRET[0]==PRECHARGE_GUARD);
    fuel_gauge.voltage_value=2.7f;usb_tick();assert(cd_high);
    for (float v : {0.001f,1.99f,2.0f}) {
        reset();power_manager._battery_settings=settings;
        fuel_gauge.voltage_value=v;usb_tick();
        assert(cd_high && battery_controller.session_stopped());
    }
    reset();power_manager._battery_settings=settings;
    fuel_gauge.voltage_value=0;regs[0]=0xc8;usb_tick();
    assert(cd_high && battery_controller.session_stopped());
    reset();power_manager._battery_settings=settings;
    power_manager.in_startup=false;fuel_gauge.voltage_value=0;usb_tick();
    assert(cd_high && battery_controller.session_stopped());
    reset();power_manager._battery_settings=settings;
    fuel_gauge.voltage_value=0;usb_tick();
    fuel_gauge.voltage_value=2.0f;usb_tick();
    assert(cd_high && battery_controller.session_stopped());
}
static void recovery_tests(uint8_t imu) {
    const auto &settings=battery_profile_for_imu(imu)->settings;
    for (float v : {0.f,1.99f,2.f}) {
        reset();power_manager._battery_settings=settings;
        fuel_gauge.voltage_value=v;
        power_manager.configure_charger_for_startup();
        assert(!power_manager.check_battery());
        for (int i=0;i<3;i++) {
            usb_tick();
            assert(cd_high && published_msg.charging_state==FAULT);
        }
    }

    reset();power_manager._battery_settings=settings;
    power_manager.configure_charger_for_startup();
    fuel_gauge.voltage_value=2.4f;
    fuel_gauge.current_ma=imu==0x68?6.f:4.f;
    fuel_gauge.voltage_valid=false;
    regs[0]=0xc0;regs[1]=0x20;
    usb_tick();assert(cd_high);
    fuel_gauge.voltage_valid=true;
    usb_tick();assert(!cd_high && published_msg.charging_state==PRECHARGING);
    const int64_t start=power_manager.precharge_start;
    const int64_t deadline=power_manager.precharge_timer.deadline;
    assert(deadline-start>=1800000 && deadline-start<1800010);
    assert(regs[4]==(imu==0x68?0x82:0x22));
    clock_us=(start+600000)*1000;
    fuel_gauge.status.CHGINH=true;
    usb_tick();assert(cd_high);
    fuel_gauge.status.CHGINH=false;regs[0]=0;
    usb_tick();usb_tick();assert(!cd_high && power_manager.precharge_timer.deadline==deadline);
    fuel_gauge.temperature_value=12.f;fuel_gauge.voltage_value=3.10f;
    regs[0]=0x40;regs[1]=0;
    usb_tick();assert(power_manager.precharging && regs[4]!=(uint8_t)0x92);
    // Include the short CHGINH pause and the register setup above.
    clock_us=(start+901000)*1000;
    // At 3.10 V the gauge can be above 3 V while BAT_UVLO is still active.
    regs[0]=0xc0;regs[1]=0x20;
    usb_tick();
    assert(!cd_high && power_manager.precharging && power_manager.precharge_timer.deadline==deadline);
    assert(battery_controller.read_termination_control().mAh==settings.i_precharge);
    assert(battery_controller.read_charging_control().mAh==(imu==0x68?6.f:5.f));
    fail_read=1;
    usb_tick();
    assert(!cd_high && power_manager.precharging && power_manager.precharge_timer.deadline==deadline);
    assert(battery_controller.read_termination_control().mAh==settings.i_precharge);
    fail_read=-1;regs[0]=0x40;regs[1]=0;fuel_gauge.voltage_value=3.16f;
    usb_tick();
    assert(!cd_high && !power_manager.precharging && power_manager.precharge_timer.deadline==-1);
    assert(regs[4]==0x92 && battery_controller.read_charging_control().mAh==(imu==0x68?50:40));
    assert(retained.GPREGRET[0]==0);

    for (int pause : {0,1,2,3}) {
        reset();power_manager._battery_settings=settings;
        regs[0]=0x40;fuel_gauge.voltage_value=2.7f;usb_tick();
        const auto began=power_manager.precharge_start;
        const auto end=power_manager.precharge_timer.deadline;
        clock_us=(began+1000)*1000;
        if (pause==0) fuel_gauge.status.CHGINH=true;
        if (pause==1) fuel_gauge.temperature_valid=false;
        if (pause==2) {power_manager.gauge_check_pending=true;fuel_gauge.state.valid=false;}
        if (pause==3) {power_manager.profile_pending=true;fail_write=3;}
        usb_tick();assert(cd_high);
        clock_us=(began+901000)*1000;
        fuel_gauge.status.CHGINH=false;fuel_gauge.temperature_valid=true;
        fuel_gauge.state={};fail_write=-1;
        fuel_gauge.voltage_value=3.16f;usb_tick();
        assert(power_manager.precharging && !cd_high && power_manager.precharge_timer.deadline==end);
        clock_us=end*1000;usb_tick();
        assert(cd_high && battery_controller.session_stopped());
    }
    reset();power_manager._battery_settings=settings;
    regs[0]=0x40;fuel_gauge.voltage_value=2.7f;usb_tick();
    const auto began=power_manager.precharge_start;
    clock_us=(began+300000)*1000;fuel_gauge.temperature_value=46.f;usb_tick();
    clock_us=(began+600000)*1000;fuel_gauge.temperature_value=25.f;
    fuel_gauge.voltage_value=3.16f;usb_tick();
    clock_us=(began+1199000)*1000;usb_tick();assert(power_manager.precharging);
    clock_us=(began+1201000)*1000;usb_tick();assert(!power_manager.precharging && !cd_high);
    fuel_gauge.voltage_value=2.7f;usb_tick();
    assert(power_manager.precharging && power_manager.precharge_timer.deadline==began+1800000);
    fuel_gauge.voltage_value=3.16f;usb_tick();assert(power_manager.precharging);

    reset();power_manager._battery_settings=settings;
    fuel_gauge.voltage_value=3.10f;regs[0]=0xc0;regs[1]=0x20;
    power_manager.configure_charger_for_startup();
    assert(!power_manager.check_battery() && !cd_high && power_manager.precharging);
    assert(battery_controller.read_termination_control().mAh==settings.i_precharge);

    reset();power_manager._battery_settings=settings;
    fuel_gauge.voltage_value=3.10f;fail_read=1;
    power_manager.configure_charger_for_startup();
    assert(!power_manager.check_battery() && cd_high && !battery_controller.session_stopped());
    fail_read=-1;usb_tick();
    assert(!cd_high && !power_manager.precharging && regs[4]==0x92);

    for (int fault : {0,1,2}) {
        reset();power_manager._battery_settings=settings;
        fuel_gauge.voltage_value=2.7f;
        regs[0]=0xc0;regs[1]=0x20;
        usb_tick();assert(power_manager.precharging && !cd_high);
        const auto began=power_manager.precharge_start;
        clock_us=(began+1079000)*1000;
        usb_tick();assert(!cd_high);
        if(fault==0) {
            regs[0]=0xc8; // IC safety timer wins before the software limit.
            clock_us=(began+1080000)*1000;
        } else {
            clock_us=(began+1799000)*1000;
            usb_tick();assert(!cd_high);
            clock_us=(began+1800000)*1000;
            if(fault==1) {
                // Deadline must be enforced without the bus or a ready gauge.
                power_manager.gauge_check_pending=true;
                fuel_gauge.state.valid=false;
                PowerManager::precharge_timeout(nullptr);
                assert(cd_high);
            }
        }
        usb_tick();
        assert(cd_high && published_msg.charging_state==FAULT && retained.GPREGRET[0]==PRECHARGE_GUARD);
        fuel_gauge.state={};regs[0]=0;regs[1]=0;
        usb_tick();usb_tick();assert(cd_high);
        // A PG glitch with VBUS present must not clear the timeout.
        usb_power=false;vbus_present=true;
        PowerManager::power_good_callback(nullptr,nullptr,0);
        PowerManager::fuel_gauge_work_handler(nullptr);
        assert(cd_high);
        usb_power=true;PowerManager::power_good_callback(nullptr,nullptr,0);
        usb_tick();assert(cd_high);
        // Confirmed disconnect followed by reconnect allows exactly one new window.
        usb_power=false;vbus_present=false;
        PowerManager::power_good_callback(nullptr,nullptr,0);
        usb_power=true;PowerManager::power_good_callback(nullptr,nullptr,0);
        usb_tick();
        assert(!cd_high && power_manager.precharging && power_manager.precharge_start>began);
        assert(battery_controller.read_termination_control().mAh==settings.i_precharge);
    }
}
static void shutdown_tests() {
    for (unsigned pin : {0u,unsigned(pg_gpios),unsigned(int_gpios)}) {
        for (int path : {0,1,2}) {
            reset();usb_power=false;power_manager.rail_ready=true;power_manager.in_startup=false;
            fail_irq_pin=pin;fuel_gauge.wake_result=-EIO;
            try {
                if (path==0) {
                    regs[8]=1;
                    PowerManager::battery_controller_work_handler(nullptr);
                } else if (path==1) {
                    fuel_gauge.status.SYSDWN=true;
                    PowerManager::fuel_gauge_work_handler(nullptr);
                    assert(shutdown_requests==1);
                    PowerManager::power_down_work_handler(nullptr);
                } else {
                    power_manager.power_down(); // auto-off
                }
                assert(false);
            } catch (Shutdown mode) {assert(mode==Shutdown::Off);}
            assert((wake_pins & (BIT(pg_gpios)|BIT(int_gpios))) && !cd_high);
            assert(stopped_sensors==1 && suspended==(BIT(ls_3_3)|BIT(ls_1_8)|BIT(ls_sd)|BIT(cons)));
            assert(!retained.GPREGRET[0] && !retained.GPREGRET[1]);
            fail_irq_pin=0;
        }
    }
    reset();usb_power=false;fail_irq_pin=~0u;
    assert(power_manager.power_down()==-EIO && !stopped_sensors && !suspended);
    fail_irq_pin=0;
    std::puts("PASS: button, SYSDWN and auto-off enter System OFF with a usable wake source");
    reset();usb_power=vbus_present=true;power_manager.rail_ready=true;power_manager.in_startup=false;
    regs[8]=1; // WAKE2 while the application is running on USB.
    try {PowerManager::battery_controller_work_handler(nullptr);assert(false);}
    catch (Shutdown mode) {assert(mode==Shutdown::Reboot);}
    assert(retained.GPREGRET[1]==CLEANUP_CHARGING_OFF_MARKER);
    std::puts("PASS: power button on USB requests a charging-only boot");
    for(int attach : {0,1}) {
        reset();usb_power=!attach;change_usb=attach;
        try {power_manager.power_down();assert(false);}
        catch (Shutdown mode) {assert(mode==Shutdown::Reboot);}
        assert(retained.GPREGRET[1]==CLEANUP_CHARGING_OFF_MARKER);
    }
    std::puts("PASS: cable changes during shutdown request an off-mode boot");
    for (int lag : {0, 40, 100, 1000}) {
        reset();vbus_present=true;power_manager.power_on=false;
        fuel_gauge.voltage_value=2.7f;usb_tick();PowerManager::precharge_timeout(nullptr);
        const auto start=k_uptime_get();
        usb_power=false;vbus_removed_at=start+lag;
        PowerManager::power_good_callback(nullptr,nullptr,0);
        try {power_manager.power_down();assert(false);}
        catch (Shutdown mode) {assert(mode==Shutdown::Off);}
        assert(k_uptime_get()-start==(lag==0?0:lag==40?50:100));
        assert(bool(retained.GPREGRET[0])==(lag>100));
        assert(cd_high==(lag>100));
    }
    std::puts("PASS: System OFF observes late VBUS removal and never waits indefinitely");
    reset();power_manager.in_startup=false;power_manager.rail_ready=true;
    fuel_gauge.voltage_value=2.7f;fuel_gauge.status.SYSDWN=true;usb_tick();
    assert(shutdown_requests==1 && !retained.GPREGRET[0] && cd_high);
    try {PowerManager::power_down_work_handler(nullptr);assert(false);}
    catch (Shutdown mode) {assert(mode==Shutdown::Reboot);}
    assert(retained.GPREGRET[1]==CLEANUP_CHARGING_OFF_MARKER);
    power_manager.in_startup=true;power_manager.power_on=false;
    assert(!power_manager.check_battery() && !cd_high && power_manager.precharging);
    reset();power_manager.in_startup=false;power_manager.rail_ready=true;
    fuel_gauge.voltage_value=2.7f;usb_tick();
    fuel_gauge.status.SYSDWN=true;usb_tick();
    assert(!shutdown_requests && !cd_high && retained.GPREGRET[0]==PRECHARGE_GUARD);
    PowerManager::power_down_work_handler(nullptr); // stale request
    usb_power=false;PowerManager::power_good_callback(nullptr,nullptr,0);
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(shutdown_requests==1 && !retained.GPREGRET[0]);
    try {PowerManager::power_down_work_handler(nullptr);assert(false);}
    catch (Shutdown mode) {assert(mode==Shutdown::Off);}
    std::puts("PASS: SYSDWN preserves recovery on USB and shuts down on battery");
}
static void update_start_tests() {
    for (bool pending : {false,true}) {
        reset();power_manager.power_on=false;power_manager.resume_update=pending;
        power_manager.rail_ready=true;
        fuel_gauge.voltage_valid=false;usb_tick();
        assert(!power_manager.power_on && cd_high);
        fuel_gauge.voltage_valid=true;fuel_gauge.status.SYSDWN=true;usb_tick();
        assert(!power_manager.power_on);
        fuel_gauge.status.SYSDWN=false;usb_tick();
        assert(power_manager.power_on==pending && !power_manager.resume_update && !cd_high);
    }
    reset();power_manager.power_on=false;power_manager.resume_update=true;
    usb_tick();assert(!power_manager.power_on); // 3V3 still unavailable
    power_manager.rail_ready=true;fuel_gauge.voltage_value=2.4f;usb_tick();
    assert(power_manager.precharging && !power_manager.power_on);
    PowerManager::precharge_timeout(nullptr);usb_tick();
    assert(!power_manager.power_on && cd_high);
    usb_power=false;PowerManager::power_good_callback(nullptr,nullptr,0);
    usb_power=true;PowerManager::power_good_callback(nullptr,nullptr,0);
    fuel_gauge.voltage_value=3.8f;usb_tick();
    assert(!power_manager.power_on && !power_manager.resume_update && !cd_high);
    reset();power_manager.power_on=false;power_manager.resume_update=true;
    regs[8]=1;PowerManager::battery_controller_work_handler(nullptr);
    assert(power_manager.power_on && !power_manager.resume_update);
    std::puts("PASS: resume only a pending update after a valid check in the same USB session");
}
int main() {
    for (uint8_t imu : {0x68,0x69,0x00}) startup_zero_tests(imu);
    std::puts("PASS: retry an initial zero without bypassing the gauge, voltage cutoff or timer");
    update_start_tests();
    shutdown_tests();
    for (uint8_t imu : {0x68,0x69,0x00}) recovery_tests(imu);
    std::puts("PASS: voltage gates, recovery, both timers, persistent fault until USB removal and retry");
    for (uint8_t imu : {0x68,0x69,0x00}) {
        reset();power_manager.in_startup=false;vbus_present=true;
        power_manager._battery_settings=battery_profile_for_imu(imu)->settings;
        fuel_gauge.voltage_value=2.7f;usb_tick();
        PowerManager::precharge_timeout(nullptr);
        usb_power=false;
        PowerManager::power_good_callback(nullptr,nullptr,0);
        PowerManager::fuel_gauge_work_handler(nullptr);
        assert(scheduled_delay==25 && battery_controller.session_stopped());
        PowerManager::charge_ctrl_work_handler(nullptr);
        assert(scheduled_delay==100 && battery_controller.session_stopped());
        vbus_present=false;scheduled_delay=-1;
        PowerManager::charge_ctrl_work_handler(nullptr);
        assert(!battery_controller.session_stopped() && !cd_high && scheduled_delay==-1);
        usb_power=vbus_present=true;PowerManager::power_good_callback(nullptr,nullptr,0);
        assert(cd_high);
        usb_tick();assert(power_manager.precharging && !cd_high && !shutdown_requests);
    }
    std::puts("PASS: delayed VBUS removal clears a timeout, polling stops on battery");
    reset();usb_tick();usb_power=false;
    PowerManager::power_good_callback(nullptr,nullptr,0);
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(!cd_high);
    usb_power=true;PowerManager::power_good_callback(nullptr,nullptr,0);
    assert(cd_high);
    battery_controller.enable_charge(); // Finish a stale worker from before the edge.
    assert(cd_high);
    fuel_gauge.temperature_value=46.f;usb_tick();assert(cd_high);
    fuel_gauge.temperature_value=25.f;usb_tick();assert(!cd_high);
    std::puts("PASS: PG holds CD immediately until the new battery check");
    for (unsigned pin : {pg_gpios,int_gpios}) {
        fail_irq_pin=pin;
        reset();
        assert((battery_controller.set_power_connect_callback(PowerManager::power_good_callback)!=0)==(pin==pg_gpios));
        battery_controller.exit_high_impedance();
        assert(cd_high && battery_controller.configure_3v3_at_boot()==0);
        power_manager.configure_charger_for_startup();
        assert(cd_high && regs[5]==0x78);
        assert(power_manager.check_battery() && !cd_high);
    }
    fail_irq_pin=0;
    reset();usb_power=false;
    PowerManager::charge_ctrl_work_handler(nullptr);
    assert(scheduled_delay==-1 && !battery_update_pending);
    power_manager.poll_usb=true;
    PowerManager::charge_ctrl_work_handler(nullptr);
    assert(scheduled_delay==1 && power_manager.last_charging_state==0);
    battery_update_pending=false;regs[3]=3;
    PowerManager::charge_ctrl_work_handler(nullptr);
    assert(!battery_update_pending && regs[3]==3);
    usb_power=true;regs[0]=0xc0;
    PowerManager::charge_ctrl_work_handler(nullptr);
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(!cd_high && regs[3]==0x94 && battery_update_pending);
    std::puts("PASS: missing PG interrupt falls back to USB polling and restores setup on insertion");
    reset();usb_power=false;
    battery_controller.exit_high_impedance();
    assert(cd_high);
    battery_controller.enter_high_impedance();
    assert(!cd_high);
    battery_controller.exit_high_impedance();
    usb_power=true; // USB arrives before the battery-only I2C access ends.
    battery_controller.enter_high_impedance();
    assert(cd_high);
    assert(power_manager.check_battery() && !cd_high);
    battery_controller.disable_charge();
    battery_controller.exit_high_impedance();
    battery_controller.enter_high_impedance();
    assert(cd_high); // A USB status read must preserve an actual charge inhibit.
    std::puts("PASS: CD waits for cell validation and wakes I2C on battery power");
    for (uint8_t address : {uint8_t(0x68), uint8_t(0x69), uint8_t(0)}) {
        reset();power_manager._battery_settings=battery_profile_for_imu(address)->settings;
        regs[3]=0x03; // Retained CE and HZ_MODE both block charging.
        power_manager.configure_charger_for_startup();
        assert(cd_high && power_manager.check_battery() && !cd_high);
        assert((regs[3]&3)==0);
        assert(battery_controller.read_charging_control().mAh==power_manager._battery_settings.i_charge);
        assert(std::fabs(battery_controller.read_battery_voltage_control()-power_manager._battery_settings.u_term)<0.005f);
    }
    reset();usb_power=false;power_manager.configure_charger_for_startup();
    assert(!cd_high); // setup returns the battery-only interface to high-Z.
    std::puts("PASS: startup verifies each profile before enabling USB charging");
    // A non-ready charger state must not suppress retries after a partial setup.
    for (int reg : {2,3,4,5,9}) {
        for(int mode=0;mode<3;mode++) {
            reset();regs[0]=0xc0;regs[2]=0x80;regs[3]=3;
            power_manager.last_charging_state=0;
            if(mode==0)fail_write=reg;
            if(mode==1)drop_write=reg;
            if(mode==2)fail_read=reg;
            usb_tick();
            assert(battery_controller.needs_setup() && battery_update_pending);
            assert(cd_high);
            fail_write=drop_write=fail_read=-1;
            usb_tick();
            assert(!battery_controller.needs_setup() && !cd_high);
            assert(regs[2]==0 && regs[3]==0x94 && regs[4]==0x92 && regs[5]==0x78 && regs[9]==0x1a);
        }
    }
    reset();regs[3]=0x98;drop_write=3;
    power_manager.configure_charger_for_startup();
    assert(cd_high && battery_controller.needs_setup());
    fail_read=3;drop_write=-1;
    usb_tick();
    assert(cd_high && battery_controller.needs_setup());
    fail_read=-1;usb_tick();
    assert(!cd_high && !battery_controller.needs_setup());
    std::puts("PASS: failed, dropped and unreadable profile writes retry and clear retained settings on USB");
    for (uint8_t imu : {0x68,0x69,0x00}) {
        for (int reg : {2,3,4,5,9}) {
            reset();regs[0]=0x40;power_manager._battery_settings=battery_profile_for_imu(imu)->settings;
            usb_tick();assert(!cd_high && !power_manager.profile_pending);
            const auto expected=regs[reg];
            regs[reg]^=reg==2 ? 0x80 : 0x02; // Keep STAT at Charging across the fault.
            drop_write=reg;usb_tick();assert(cd_high);
            drop_write=-1;usb_tick();
            assert(!cd_high && regs[reg]==expected && !battery_controller.needs_setup());
        }
    }
    reset();regs[0]=0x40;usb_tick();
    fuel_gauge.voltage_value=3.10f;regs[1]=0x20;usb_tick();
    assert(power_manager.precharging && !cd_high && regs[4]==0x22);
    regs[4]=0x92;usb_tick();
    assert(power_manager.precharging && !cd_high && regs[4]==0x22);
    std::puts("PASS: register drift and UVLO are detected without a Ready or fault transition");
    reset();configured();regs[0]=0xc0;regs[1]=0x20;
    power_manager.gauge_check_pending=true;
    fuel_gauge.voltage_valid=false;fuel_gauge.voltage_value=0;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(cd_high && !power_manager.precharging);
    fuel_gauge.voltage_valid=true;fuel_gauge.voltage_value=2.8f;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(!cd_high && !power_manager.gauge_check_pending);
    std::puts("PASS: no charge before a valid reading, then precharge on gauge recovery");
    for(uint8_t address : {0x68,0x69,0x00}) {
        reset();power_manager._battery_settings=battery_profile_for_imu(address)->settings;
        configured();assert(power_manager.check_battery() && !cd_high);
        assert(std::fabs(battery_controller.read_battery_voltage_control()-power_manager._battery_settings.u_term)<0.005f);
        assert(battery_controller.read_charging_control().mAh==power_manager._battery_settings.i_charge);
    }
    std::puts("PASS: VARTA, Grepow and fallback profiles program/read back correctly");
    reset();power_manager._battery_settings=battery_profile_for_imu(0x68)->settings;
    configured();fuel_gauge.temperature_value=45.0f;
    assert(power_manager.check_battery() && !cd_high);
    assert(battery_controller.read_charging_control().mAh==100.0f);
    fuel_gauge.temperature_value=45.1f;
    assert(!power_manager.check_battery() && cd_high);
    fuel_gauge.temperature_value=14.9f;
    assert(power_manager.check_battery() && battery_controller.read_charging_control().mAh==50.0f);
    std::puts("PASS: VARTA uses 100 mA, 45 C maximum and the existing reduced-current behavior");
    for (uint8_t address : {uint8_t(0x68), uint8_t(0x69), uint8_t(0)}) {
        reset();power_manager._battery_settings=battery_profile_for_imu(address)->settings;
        fuel_gauge.voltage_value=2.4f;
        configured();assert(!power_manager.check_battery() && !cd_high);
        power_manager.last_charging_state=0;usb_tick();
        assert(!cd_high && power_manager.precharging);
        assert(battery_controller.read_termination_control().mAh==(address==0x68?6.f:4.5f));
        assert(battery_controller.read_charging_control().mAh==(address==0x68?6.f:5.f));
        assert(std::fabs(battery_controller.read_battery_voltage_control()-power_manager._battery_settings.u_term)<0.005f);
    }
    reset();configured();fuel_gauge.temperature_value=46.0f;
    assert(!power_manager.check_battery() && cd_high);
    power_manager.last_charging_state=0;power_manager.charge_task();
    assert(cd_high);
    fuel_gauge.temperature_value=12;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(!cd_high && battery_controller.read_charging_control().mAh==40);
    power_manager.last_charging_state=0;power_manager.charge_task();
    assert(!cd_high && battery_controller.read_charging_control().mAh==40);
    fuel_gauge.temperature_value=25;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(battery_controller.read_charging_control().mAh==90);
    std::puts("PASS: charger setup preserves temperature inhibition and reduced current until recovery");
    reset();configured();fuel_gauge.voltage_value=2.4f;
    power_manager.last_charging_state=0;drop_write=5;regs[5]=0x8c;
    usb_tick();assert(cd_high);
    drop_write=-1;usb_tick();assert(!cd_high && regs[5]==0x78);
    std::puts("PASS: recovery keeps the appropriate precharge and voltage limits across setup retries");
    for (uint8_t initial : {uint8_t(0x7c),uint8_t(0xfd),uint8_t(0x64)}) {
        reset();regs[7]=initial;
        assert(battery_controller.configure_3v3_at_boot()==0);
        assert(!lsctrl_high && regs[7]==(0x64 | (initial & 1)));
        lsctrl_high=true;configured();
        assert(lsctrl_high && regs[7]==(0x64 | (initial & 1)));
    }
    std::puts("PASS: startup disables both enable paths, programs 3.3 V and retains it during charging setup");
    for (uint8_t flags : {1, 2, 3}) {
        reset(); regs[7] = 0x7c; regs[8] = 0x68 | flags;
        assert(battery_controller.configure_3v3_at_boot() == 0);
        assert((regs[8] & 3) == 0);
        const button_state wake = battery_controller.read_button_state();
        assert(wake.wake_2 == bool(flags & 1) && wake.wake_1 == bool(flags & 2));
        const button_state consumed = battery_controller.read_button_state();
        assert(!consumed.wake_1 && !consumed.wake_2);
    }
    reset(); regs[7] = 0x64; regs[8] = 0x69;
    (void)battery_controller.read_ldo_voltage();
    regs[8] = 0x6a;
    const button_state combined = battery_controller.read_button_state();
    assert(combined.wake_1 && combined.wake_2);
    std::puts("PASS: LDO reads preserve button events once, including later live flags");
    for (int mode=0;mode<3;mode++) {
        reset();regs[7]=0x7c;
        if(mode==0)fail_write=7;
        if(mode==1)drop_write=7;
        if(mode==2)fail_read=7;
        assert(battery_controller.configure_3v3_at_boot()==-EIO && !lsctrl_high);
    }
    reset();regs[7]=0xfc;drop_write=7;
    assert(battery_controller.configure_3v3_at_boot()==-EIO && !lsctrl_high);
    std::puts("PASS: failed, ignored and unreadable 3.3 V writes leave LSCTRL low");
    reset();fail_read=7;
    const auto start=clock_us.load();
    power_manager.configure_3v3(3);
    assert(!power_manager.rail_ready && ldo_reads==3 && clock_us-start>=40000);
    power_manager.configure_charger_for_startup();
    assert(power_manager.check_battery());
    assert(!cd_high && !lsctrl_high);
    power_manager.configure_3v3(1);
    assert(ldo_reads==4 && !cd_high && !power_manager.rail_ready);
    fail_read=-1;
    power_manager.configure_3v3(1);
    assert(!cd_high && power_manager.rail_ready && regs[7]==0x64);
    lsctrl_high=true;
    power_manager.configure_3v3(1);
    assert(lsctrl_high);
    std::puts("PASS: 3.3 V retries preserve charging and leave a working rail alone");
    reset();configured();regs[0]=0x40;fuel_gauge.status.CHGINH=true;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(cd_high && power_manager.charging_disabled && published_msg.charging_state==FAULT);
    power_manager.last_charging_state=0;power_manager.charge_task();
    assert(cd_high);
    fuel_gauge.status.CHGINH=false;fuel_gauge.status.valid=false;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(cd_high);
    fuel_gauge.status.valid=true;fuel_gauge.temperature_valid=false;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(cd_high);
    fuel_gauge.temperature_valid=true;fuel_gauge.temperature_value=46;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(cd_high);
    fuel_gauge.temperature_value=25;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(!cd_high && !power_manager.charging_disabled);
    std::puts("PASS: CHGINH remains effective until valid status and temperature allow automatic recovery");

    reset();configured();
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(published_msg.charging_state==POWER_CONNECTED);
    fail_read=0;PowerManager::fuel_gauge_work_handler(nullptr);
    assert(published_msg.charging_state==POWER_CONNECTED);
    fail_read=-1;regs[0]=0xc0;regs[1]=0x20;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(published_msg.charging_state==PRECHARGING);
    regs[0]=0xc8; // Timer expired with BAT_UVLO still asserted.
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(published_msg.charging_state==FAULT);
    std::puts("PASS: pending USB power remains visible and a timer fault overrides stale precharge current");

    reset();configured();regs[0]=0x40;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(published_msg.charging_state==CHARGING && published_msg.battery_level==70);
    fail_read=0;power_manager.charge_task();
    assert(battery_update_pending);
    fail_read=-1;usb_power=false; // Leave the old hardware status at charging.
    PowerManager::power_good_callback(nullptr,nullptr,0);
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(charge_cancellations==1 && published_msg.charging_state==DISCHARGING);
    usb_power=true;regs[0]=0x40;
    PowerManager::power_good_callback(nullptr,nullptr,0);
    power_manager.charge_task();PowerManager::fuel_gauge_work_handler(nullptr);
    assert(!cd_high && published_msg.charging_state==CHARGING);
    std::puts("PASS: unplug clears stale charging status and reconnect resumes after a transient error");

    reset();configured();pause_worker=true;block_configuration=true;
    std::thread old_worker([]{assert(power_manager.check_battery());});
    {std::unique_lock<std::mutex> lock(signals);assert(cv.wait_for(lock,std::chrono::seconds(2),[]{return worker_at_voltage;}));}
    std::atomic<bool> command_started{false};
    std::thread command([&]{command_started=true;assert(cmd_setup_fuel_gauge(nullptr,0,nullptr)==0);});
    while(!command_started)std::this_thread::yield();
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    {std::lock_guard<std::mutex> lock(signals);assert(!configuration_entered);release_worker=true;cv.notify_all();}
    {std::unique_lock<std::mutex> lock(signals);assert(cv.wait_for(lock,std::chrono::seconds(2),[]{return configuration_entered;}));}
    std::atomic<bool> new_finished{false};
    std::thread new_worker([&]{assert(power_manager.check_battery());new_finished=true;});
    std::this_thread::sleep_for(std::chrono::milliseconds(30));assert(!new_finished);
    {std::lock_guard<std::mutex> lock(signals);release_configuration=true;cv.notify_all();}
    old_worker.join();command.join();new_worker.join();
    std::puts("PASS: manual configuration waits for in-flight work and blocks new work");
    pause_worker=false;block_configuration=false;
    assert(cmd_setup_fuel_gauge(nullptr,0,nullptr)==0 && reboots==2);
    std::puts("PASS: reboot releases the bus before draining other workers");
    reset();configured();regs[0]=0x40;fuel_gauge.setup_result=-ETIMEDOUT;
    assert(cmd_setup_fuel_gauge(nullptr,0,nullptr)==-ETIMEDOUT && reboots==2);
    for(op_state state : {op_state{false,false,true}, {true,true,true}, {true,false,false}}) {
        fuel_gauge.state=state;
        power_manager.charge_task();
        PowerManager::fuel_gauge_work_handler(nullptr);
        assert(!published && power_manager.gauge_check_pending && battery_update_pending);
    }
    fuel_gauge.state={};fuel_gauge.temperature_value=46.0f;
    PowerManager::fuel_gauge_work_handler(nullptr);
    assert(published==1 && !power_manager.gauge_check_pending && cd_high);
    std::puts("PASS: failed setup skips unavailable measurements and checks temperature on recovery");
    clock_us=300;BMX160 imu;assert(imu.detect());
    assert(clock_us>=10300 && imu._addr==0x69 && imu._standalone_bmi160);
    std::puts("PASS: a sensor requiring 10 ms POR is identified after rail startup");
}
