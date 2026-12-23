#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <zephyr/kernel.h>

#define k_malloc malloc
#define k_free free
#define GPIO_DT_SPEC_GET_OR(...) gpio_dt_spec{&fake_device,6}
#define CONFIG_BATTERY_SYSDOWN_SET_OFFSET 250
#define CONFIG_BATTERY_SYSDOWN_HYSTERESIS 100
#define CONFIG_BATTERY_FD_SET_OFFSET 100
#define CONFIG_BATTERY_FD_HYSTERESIS 100
#define CONFIG_BATTERY_FC_VOLTAGE_OFFSET 10
static int64_t k_uptime_get() { return clock_us.load()/1000; }
#include "BQ27220.cpp"
#include "battery_profile.h"

const device fake_device{};
std::atomic<uint64_t> clock_us{0};
bool cd_high=false,usb_power=true,lsctrl_high=false;
static bool config,exit_sent,profile_written,sealed;
static int polls;
static enum Fault { None, Transient, Offline, LostEnter, StuckEnter, BadProfile, StuckExit, UnreadableExit } fault;

int i2c_burst_read(const device *,uint16_t,uint8_t reg,uint8_t *data,uint32_t len) {
    std::memset(data,0,len);
    if (fault==Offline) return -EIO;
    if (reg==BQ27220::OP_STAT) {
        assert(++polls<100);
        if ((fault==Transient && polls==2) || (fault==UnreadableExit && exit_sent)) return -EIO;
        if (config) data[1]=4;
    }
    return 0;
}

int i2c_burst_write(const device *,uint16_t,uint8_t reg,const uint8_t *data,uint32_t) {
    if (reg==BQ27220::CTRL) {
        if (*data==BQ27220::CONFIG_UPDATE_ENTER) {
            if (fault==LostEnter) return -EIO;
            config=fault!=StuckEnter;
        } else if (*data==BQ27220::CONFIG_UPDATE_EXIT) {
            exit_sent=true;
            config=fault==StuckExit;
        } else if (*data==BQ27220::SEAL) sealed=true;
    } else if (reg==BQ27220::DATA) {
        assert(config);
        profile_written=true;
        if (fault==BadProfile) return -EIO;
    }
    return 0;
}

static void check_setup(const battery_settings &settings) {
    for (auto f : {None,Transient,Offline,LostEnter,StuckEnter,BadProfile,StuckExit,UnreadableExit}) {
        fault=f;
        config=exit_sent=profile_written=sealed=false;
        polls=0;
        clock_us=0;
        assert(fuel_gauge.begin()==0);
        const int ret=fuel_gauge.setup(settings);
        assert(k_uptime_get()<8000);
        assert(profile_written==(f!=Offline && f!=LostEnter && f!=StuckEnter));
        assert(exit_sent==profile_written);
        assert(sealed==(f==None || f==Transient));
        if (sealed) assert(ret==0);
        else if (f==Offline || f==LostEnter || f==BadProfile) assert(ret==-EIO);
        else assert(ret==-ETIMEDOUT && k_uptime_get()>=5000);
    }
}

int main() {
    for (uint8_t imu : {0x68,0x69,0x00}) check_setup(battery_profile_for_imu(imu)->settings);
    std::puts("PASS: bounded gauge entry and exit, profile errors and failed status reads on all profiles");
    for (auto f : {Offline,None}) {
        fault=f;
        bool valid;
        assert(fuel_gauge.voltage(&valid)==0 && valid==(f==None));
        assert(fuel_gauge.temperature(&valid)<-270 && valid==(f==None));
        assert(fuel_gauge.battery_status().valid==(f==None));
        assert(!fuel_gauge.gauging_state().edv1);
    }
    std::puts("PASS: gauge distinguishes failed reads from valid zero registers");
}
