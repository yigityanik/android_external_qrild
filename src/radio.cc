// SPDX-License-Identifier: Apache-2.0
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <android/log.h>
#include <sys/system_properties.h>

#include <climits>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include <aidl/android/hardware/radio/RadioAccessFamily.h>

#include "gen/config_base.h"
#include "data.h"
#include "data_call.h"
#include "gen/messaging_base.h"
#include "gen/modem_base.h"
#include "gen/network_base.h"
#include "gen/sim_base.h"
#include "gen/voice_base.h"
#include "qmi_glue.h"
#include "voice.h"

#define LOG_TAG "qrild"
#define ALOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define ALOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace radio = ::aidl::android::hardware::radio;
namespace config = radio::config;
namespace modem = radio::modem;
namespace network = radio::network;
namespace sim = radio::sim;
namespace voice = radio::voice;

using radio::RadioIndicationType;
using radio::RadioTechnology;

static int gNumSlots = 1;
static std::mutex gPowerLock;
static bool gSlotPower[2] = {true, true};

static int detectNumSlots() {
    char val[PROP_VALUE_MAX] = "";
    __system_property_get("persist.radio.multisim.config", val);
    return strcmp(val, "dsds") == 0 ? 2 : 1;
}

static std::string mncString(int mcc, int mnc) {
    static const int three[] = {302, 310, 311, 312, 313, 314, 315, 316, 334, 338, 342, 344,
                                346, 348, 354, 356, 358, 360, 365, 376, 405, 708, 722, 732};
    char buf[8];
    bool wide = mnc >= 100;
    for (int m : three) wide |= m == mcc;
    snprintf(buf, sizeof(buf), wide ? "%03d" : "%02d", mnc);
    return buf;
}

static std::string mccString(int mcc) {
    char buf[8];
    snprintf(buf, sizeof(buf), "%03d", mcc);
    return buf;
}

static network::SignalStrength makeSignal(const glue_signal& s) {
    network::SignalStrength ss;
    ALOGI("signal: lte %d rssi %d rsrq %d rsrp %d snr %d, wcdma %d %d, gsm %d %d", s.lte_valid,
          s.lte_rssi, s.lte_rsrq, s.lte_rsrp, s.lte_snr, s.wcdma_valid, s.wcdma_rssi, s.gsm_valid,
          s.gsm_rssi);
    ss.gsm = {INT_MAX, INT_MAX, INT_MAX};
    ss.cdma = {INT_MAX, INT_MAX};
    ss.evdo = {INT_MAX, INT_MAX, INT_MAX};
    ss.lte = {INT_MAX, INT_MAX, INT_MAX, INT_MAX, INT_MAX, INT_MAX, INT_MAX};
    ss.tdscdma = {INT_MAX, INT_MAX, INT_MAX};
    ss.wcdma = {INT_MAX, INT_MAX, INT_MAX, INT_MAX};
    ss.nr.ssRsrp = ss.nr.ssRsrq = ss.nr.ssSinr = INT_MAX;
    ss.nr.csiRsrp = ss.nr.csiRsrq = ss.nr.csiSinr = INT_MAX;
    ss.nr.csiCqiTableIndex = ss.nr.timingAdvance = INT_MAX;

    if (s.lte_valid) {
        int asu = (s.lte_rssi + 113) / 2;
        ss.lte.signalStrength = asu < 0 ? 0 : (asu > 31 ? 31 : asu);
        ss.lte.rsrp = -s.lte_rsrp;
        ss.lte.rsrq = -s.lte_rsrq;
        ss.lte.rssnr = s.lte_snr;
    }
    if (s.wcdma_valid) {
        int asu = (s.wcdma_rssi + 113) / 2;
        ss.wcdma.signalStrength = asu < 0 ? 0 : (asu > 31 ? 31 : asu);
        ss.wcdma.bitErrorRate = 99;
    }
    if (s.gsm_valid) {
        int asu = (s.gsm_rssi + 113) / 2;
        ss.gsm.signalStrength = asu < 0 ? 0 : (asu > 31 ? 31 : asu);
        ss.gsm.bitErrorRate = 99;
    }
    return ss;
}

static network::RegStateResult makeRegState(const glue_serving& s) {
    network::RegStateResult r;
    ALOGI("serving: reg %d rat %d plmn %d %d-%d '%s' lac %d cid %d", s.reg_state, s.rat,
          s.plmn_valid, s.mcc, s.mnc, s.description, s.lac, s.cid);
    switch (s.reg_state) {
        case 1: r.regState = network::RegState::REG_HOME; break;
        case 2: r.regState = network::RegState::NOT_REG_MT_SEARCHING_OP; break;
        case 3: r.regState = network::RegState::REG_DENIED; break;
        case 0: r.regState = network::RegState::NOT_REG_MT_NOT_SEARCHING_OP; break;
        default: r.regState = network::RegState::UNKNOWN; break;
    }

    switch (s.rat) {
        case GLUE_RAT_LTE: r.rat = RadioTechnology::LTE; break;
        case GLUE_RAT_UMTS: r.rat = RadioTechnology::UMTS; break;
        case GLUE_RAT_GSM: r.rat = RadioTechnology::EDGE; break;
        default: r.rat = RadioTechnology::UNKNOWN; break;
    }

    r.accessTechnologySpecificInfo =
            network::AccessTechnologySpecificInfo::make<network::AccessTechnologySpecificInfo::noinit>(true);

    if (s.reg_state != 1 || !s.plmn_valid) {
        r.cellIdentity = network::CellIdentity::make<network::CellIdentity::noinit>(true);
        return r;
    }

    std::string mcc = mccString(s.mcc), mnc = mncString(s.mcc, s.mnc);
    network::OperatorInfo op = {s.description, s.description, mcc + mnc, 0};
    r.registeredPlmn = mcc + mnc;

    if (s.rat == GLUE_RAT_LTE) {
        network::CellIdentityLte lte;
        lte.mcc = mcc;
        lte.mnc = mnc;
        lte.ci = s.cid_valid ? s.cid : INT_MAX;
        lte.pci = INT_MAX;
        lte.tac = s.lac_valid ? s.lac : INT_MAX;
        lte.earfcn = INT_MAX;
        lte.operatorNames = op;
        lte.bandwidth = INT_MAX;
        r.cellIdentity = network::CellIdentity::make<network::CellIdentity::lte>(lte);
    } else if (s.rat == GLUE_RAT_UMTS) {
        network::CellIdentityWcdma w;
        w.mcc = mcc;
        w.mnc = mnc;
        w.lac = s.lac_valid ? s.lac : INT_MAX;
        w.cid = s.cid_valid ? s.cid : INT_MAX;
        w.psc = INT_MAX;
        w.uarfcn = INT_MAX;
        w.operatorNames = op;
        r.cellIdentity = network::CellIdentity::make<network::CellIdentity::wcdma>(w);
    } else {
        network::CellIdentityGsm g;
        g.mcc = mcc;
        g.mnc = mnc;
        g.lac = s.lac_valid ? s.lac : INT_MAX;
        g.cid = s.cid_valid ? s.cid : INT_MAX;
        g.arfcn = INT_MAX;
        g.bsic = 0xff;
        g.operatorNames = op;
        r.cellIdentity = network::CellIdentity::make<network::CellIdentity::gsm>(g);
    }
    return r;
}

class RadioConfig : public RadioConfigBase {
  public:
    ::ndk::ScopedAStatus getHalDeviceCapabilities(int32_t in_serial) override {
        if (mResp) mResp->getHalDeviceCapabilitiesResponse(rspInfo(in_serial), false);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getNumOfLiveModems(int32_t in_serial) override {
        if (mResp)
            mResp->getNumOfLiveModemsResponse(rspInfo(in_serial), static_cast<int8_t>(gNumSlots));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getPhoneCapability(int32_t in_serial) override {
        config::PhoneCapability cap;
        cap.maxActiveData = 1;
        cap.maxActiveInternetData = 1;
        cap.isInternetLingeringSupported = false;
        cap.logicalModemIds = gNumSlots > 1 ? std::vector<uint8_t>{0, 1} : std::vector<uint8_t>{0};
        cap.maxActiveVoice = 1;
        if (mResp) mResp->getPhoneCapabilityResponse(rspInfo(in_serial), cap);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getSimSlotsStatus(int32_t in_serial) override {
        std::vector<config::SimSlotStatus> slots;
        for (int i = 0; i < gNumSlots; i++) {
            glue_card c;
            config::SimSlotStatus slot;
            config::SimPortInfo port;
            bool present = glue_get_card(i, &c) == 0 && c.present;
            slot.cardState =
                    present ? sim::CardStatus::STATE_PRESENT : sim::CardStatus::STATE_ABSENT;
            char iccid[64] = "";
            if (present) glue_get_iccid(i, iccid, sizeof(iccid));
            port.iccId = iccid;
            port.logicalSlotId = i;
            port.portActive = true;
            slot.portInfo = {port};
            slots.push_back(slot);
        }
        if (mResp) mResp->getSimSlotsStatusResponse(rspInfo(in_serial), slots);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setPreferredDataModem(int32_t in_serial, int8_t in_modemId) override {
        if (mResp) mResp->setPreferredDataModemResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
};

class RadioModem : public RadioModemBase {
    int mSlot;

  protected:
    void onResponseFunctionsSet() override {
        bool online = false;
        glue_get_online(&online);
        mInd->rilConnected(RadioIndicationType::UNSOLICITED);
        mInd->radioStateChanged(RadioIndicationType::UNSOLICITED,
                                online ? modem::RadioState::ON : modem::RadioState::OFF);
    }

  public:
    explicit RadioModem(int slot) : mSlot(slot) {}

    ::ndk::ScopedAStatus enableModem(int32_t in_serial, bool in_on) override {
        if (mResp) mResp->enableModemResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getBasebandVersion(int32_t in_serial) override {
        char rev[256] = "";
        int rc = glue_get_revision(rev, sizeof(rev));
        if (mResp)
            mResp->getBasebandVersionResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE), rev);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getDeviceIdentity(int32_t in_serial) override {
        char imei[256] = "", svn[256] = "";
        int rc = glue_get_ids(mSlot, imei, svn, sizeof(imei));
        if (mResp)
            mResp->getDeviceIdentityResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE), imei, svn,
                    "", "");
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getImei(int32_t in_serial) override {
        char imei[256] = "", svn[256] = "";
        int rc = glue_get_ids(mSlot, imei, svn, sizeof(imei));
        modem::ImeiInfo info;
        info.type = mSlot == 0 ? modem::ImeiInfo::ImeiType::PRIMARY
                               : modem::ImeiInfo::ImeiType::SECONDARY;
        info.imei = imei;
        info.svn = svn;
        if (mResp)
            mResp->getImeiResponse(rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE),
                                   info);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getModemStackStatus(int32_t in_serial) override {
        if (mResp) mResp->getModemStackStatusResponse(rspInfo(in_serial), true);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getRadioCapability(int32_t in_serial) override {
        modem::RadioCapability rc;
        rc.session = 0;
        rc.phase = modem::RadioCapability::PHASE_CONFIGURED;
        rc.raf = static_cast<int32_t>(radio::RadioAccessFamily::GPRS) |
                 static_cast<int32_t>(radio::RadioAccessFamily::EDGE) |
                 static_cast<int32_t>(radio::RadioAccessFamily::UMTS) |
                 static_cast<int32_t>(radio::RadioAccessFamily::HSPA) |
                 static_cast<int32_t>(radio::RadioAccessFamily::LTE);
        rc.logicalModemUuid = "com.qrild.lm" + std::to_string(mSlot);
        rc.status = modem::RadioCapability::STATUS_NONE;
        if (mResp) mResp->getRadioCapabilityResponse(rspInfo(in_serial), rc);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus requestShutdown(int32_t in_serial) override {
        glue_set_online(false);
        if (mResp) mResp->requestShutdownResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus sendDeviceState(int32_t in_serial, modem::DeviceStateType in_deviceStateType,
                                         bool in_state) override {
        if (mResp) mResp->sendDeviceStateResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setRadioPower(int32_t in_serial, bool in_powerOn, bool in_forEmergencyCall,
                                       bool in_preferredForEmergencyCall) override {
        int rc = 0;
        {
            std::lock_guard<std::mutex> lock(gPowerLock);
            if (mSlot >= 0 && mSlot < 2) gSlotPower[mSlot] = in_powerOn;
            bool anyOn = gSlotPower[0] || (gNumSlots > 1 && gSlotPower[1]);
            rc = glue_set_online(anyOn);
        }
        ALOGI("slot%d setRadioPower(%d): %d", mSlot + 1, in_powerOn, rc);
        if (!rc && in_powerOn) glue_set_mode_pref_lte(mSlot);
        if (mResp)
            mResp->setRadioPowerResponse(rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE));
        if (!rc && mInd)
            mInd->radioStateChanged(RadioIndicationType::UNSOLICITED,
                                    in_powerOn ? modem::RadioState::ON : modem::RadioState::OFF);
        return ::ndk::ScopedAStatus::ok();
    }
};

static RadioError pinError(int rc) {
    if (!rc) return RadioError::NONE;
    if (rc == 12 || rc == 35 || rc == 36) return RadioError::PASSWORD_INCORRECT;
    return RadioError::MODEM_ERR;
}

class RadioSim : public RadioSimBase {
    int mSlot;

  protected:
    void onResponseFunctionsSet() override { simChanged(); }

  public:
    explicit RadioSim(int slot) : mSlot(slot) {}

    void simChanged() {
        if (mInd) mInd->simStatusChanged(RadioIndicationType::UNSOLICITED);
    }
    ::ndk::ScopedAStatus areUiccApplicationsEnabled(int32_t in_serial) override {
        if (mResp) mResp->areUiccApplicationsEnabledResponse(rspInfo(in_serial), true);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getFacilityLockForApp(int32_t in_serial, const std::string& in_facility,
                                               const std::string& in_password,
                                               int32_t in_serviceClass,
                                               const std::string& in_appId) override {
        int locked = 0;
        if (in_facility == "SC") {
            glue_card c;
            if (glue_get_card(mSlot, &c) == 0 && c.present &&
                (c.pin1_state == 1 || c.pin1_state == 2))
                locked = 1;
        }
        if (mResp) mResp->getFacilityLockForAppResponse(rspInfo(in_serial), locked);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setFacilityLockForApp(int32_t in_serial, const std::string& in_facility,
                                               bool in_lockState, const std::string& in_password,
                                               int32_t in_serviceClass,
                                               const std::string& in_appId) override {
        if (in_facility != "SC") {
            if (mResp) mResp->setFacilityLockForAppResponse(notSupported(in_serial), -1);
            return ::ndk::ScopedAStatus::ok();
        }
        int retries = -1;
        int rc = glue_set_pin_protection(mSlot, 1, in_lockState, in_password.c_str(), &retries);
        if (mResp) mResp->setFacilityLockForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus supplyIccPinForApp(int32_t in_serial, const std::string& in_pin,
                                            const std::string& in_aid) override {
        int retries = -1;
        int rc = glue_verify_pin(mSlot, 1, in_pin.c_str(), &retries);
        ALOGI("slot%d supplyIccPinForApp: rc=%d retries=%d", mSlot + 1, rc, retries);
        if (mResp) mResp->supplyIccPinForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus supplyIccPin2ForApp(int32_t in_serial, const std::string& in_pin2,
                                             const std::string& in_aid) override {
        int retries = -1;
        int rc = glue_verify_pin(mSlot, 2, in_pin2.c_str(), &retries);
        if (mResp) mResp->supplyIccPin2ForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus supplyIccPukForApp(int32_t in_serial, const std::string& in_puk,
                                            const std::string& in_pin,
                                            const std::string& in_aid) override {
        int retries = -1;
        int rc = glue_unblock_pin(mSlot, 1, in_puk.c_str(), in_pin.c_str(), &retries);
        if (mResp) mResp->supplyIccPukForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus supplyIccPuk2ForApp(int32_t in_serial, const std::string& in_puk2,
                                             const std::string& in_pin2,
                                             const std::string& in_aid) override {
        int retries = -1;
        int rc = glue_unblock_pin(mSlot, 2, in_puk2.c_str(), in_pin2.c_str(), &retries);
        if (mResp) mResp->supplyIccPuk2ForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus changeIccPinForApp(int32_t in_serial, const std::string& in_oldPin,
                                            const std::string& in_newPin,
                                            const std::string& in_aid) override {
        int retries = -1;
        int rc = glue_change_pin(mSlot, 1, in_oldPin.c_str(), in_newPin.c_str(), &retries);
        if (mResp) mResp->changeIccPinForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus changeIccPin2ForApp(int32_t in_serial, const std::string& in_oldPin2,
                                             const std::string& in_newPin2,
                                             const std::string& in_aid) override {
        int retries = -1;
        int rc = glue_change_pin(mSlot, 2, in_oldPin2.c_str(), in_newPin2.c_str(), &retries);
        if (mResp) mResp->changeIccPin2ForAppResponse(rspInfo(in_serial, pinError(rc)), retries);
        simChanged();
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getIccCardStatus(int32_t in_serial) override {
        glue_card c;
        sim::CardStatus cs;
        int rc = glue_get_card(mSlot, &c);

        cs.cardState = (!rc && c.present) ? sim::CardStatus::STATE_PRESENT : sim::CardStatus::STATE_ABSENT;
        cs.universalPinState = static_cast<sim::PinState>(c.upin_state);
        cs.gsmUmtsSubscriptionAppIndex = -1;
        cs.cdmaSubscriptionAppIndex = -1;
        cs.imsSubscriptionAppIndex = -1;
        if (cs.cardState == sim::CardStatus::STATE_PRESENT) {
            char iccid[64] = "";
            glue_get_iccid(mSlot, iccid, sizeof(iccid));
            cs.iccid = iccid;
            ALOGI("slot%d iccid %s", mSlot + 1, iccid);
        }
        cs.slotMap.physicalSlotId = mSlot;
        cs.slotMap.portId = 0;

        if (cs.cardState == sim::CardStatus::STATE_PRESENT && c.app_type) {
            sim::AppStatus app;
            app.appType = c.app_type <= 5 ? c.app_type : sim::AppStatus::APP_TYPE_UNKNOWN;
            switch (c.app_state) {
                case 1: app.appState = sim::AppStatus::APP_STATE_DETECTED; break;
                case 2: app.appState = sim::AppStatus::APP_STATE_PIN; break;
                case 3:
                case 5: app.appState = sim::AppStatus::APP_STATE_PUK; break;
                case 4: app.appState = sim::AppStatus::APP_STATE_SUBSCRIPTION_PERSO; break;
                case 7: app.appState = sim::AppStatus::APP_STATE_READY; break;
                default: app.appState = sim::AppStatus::APP_STATE_UNKNOWN; break;
            }
            app.persoSubstate = c.perso_state == 2 ? sim::PersoSubstate::READY
                                                   : static_cast<sim::PersoSubstate>(c.perso_state);
            app.aidPtr = c.aid;
            app.pin1Replaced = c.upin_replaces_pin1;
            app.pin1 = static_cast<sim::PinState>(c.pin1_state);
            app.pin2 = static_cast<sim::PinState>(c.pin2_state);
            cs.applications = {app};
            cs.gsmUmtsSubscriptionAppIndex = 0;
        }

        if (mResp) mResp->getIccCardStatusResponse(rspInfo(in_serial), cs);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getImsiForApp(int32_t in_serial, const std::string& in_aid) override {
        char imsi[256] = "";
        int rc = glue_get_imsi(mSlot, imsi, sizeof(imsi));
        if (mResp)
            mResp->getImsiForAppResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE), imsi);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus reportStkServiceIsRunning(int32_t in_serial) override {
        if (mResp) mResp->reportStkServiceIsRunningResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
};

class RadioNetwork : public RadioNetworkBase {
    int mSlot;
    int32_t mAllowedTypes = 0;

  protected:
    void onResponseFunctionsSet() override {
        servingChanged();
        signalChanged();
    }

  public:
    explicit RadioNetwork(int slot) : mSlot(slot) {}

    void servingChanged() {
        if (mInd) mInd->networkStateChanged(RadioIndicationType::UNSOLICITED);
    }
    void signalChanged() {
        glue_signal s;
        if (mInd && glue_get_signal(mSlot, &s) == 0)
            mInd->currentSignalStrength(RadioIndicationType::UNSOLICITED, makeSignal(s));
    }
    ::ndk::ScopedAStatus getAllowedNetworkTypesBitmap(int32_t in_serial) override {
        if (mResp) mResp->getAllowedNetworkTypesBitmapResponse(rspInfo(in_serial), mAllowedTypes);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setAllowedNetworkTypesBitmap(int32_t in_serial,
                                                      int32_t in_networkTypeBitmap) override {
        mAllowedTypes = in_networkTypeBitmap;
        if (mResp) mResp->setAllowedNetworkTypesBitmapResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getCellInfoList(int32_t in_serial) override {
        if (mResp) mResp->getCellInfoListResponse(rspInfo(in_serial), {});
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getDataRegistrationState(int32_t in_serial) override {
        glue_serving s;
        int rc = glue_get_serving(mSlot, &s);
        if (mResp)
            mResp->getDataRegistrationStateResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE), makeRegState(s));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getVoiceRegistrationState(int32_t in_serial) override {
        glue_serving s;
        int rc = glue_get_serving(mSlot, &s);
        if (mResp)
            mResp->getVoiceRegistrationStateResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE), makeRegState(s));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getNetworkSelectionMode(int32_t in_serial) override {
        if (mResp) mResp->getNetworkSelectionModeResponse(rspInfo(in_serial), false);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getOperator(int32_t in_serial) override {
        glue_serving s;
        int rc = glue_get_serving(mSlot, &s);
        std::string numeric;
        if (!rc && s.reg_state == 1 && s.plmn_valid)
            numeric = mccString(s.mcc) + mncString(s.mcc, s.mnc);
        else
            s.description[0] = '\0';
        if (mResp)
            mResp->getOperatorResponse(rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE),
                                       s.description, s.description, numeric);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getSignalStrength(int32_t in_serial) override {
        glue_signal s;
        int rc = glue_get_signal(mSlot, &s);
        if (mResp)
            mResp->getSignalStrengthResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE), makeSignal(s));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus isNrDualConnectivityEnabled(int32_t in_serial) override {
        if (mResp) mResp->isNrDualConnectivityEnabledResponse(rspInfo(in_serial), false);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setIndicationFilter(int32_t in_serial, int32_t in_indicationFilter) override {
        if (mResp) mResp->setIndicationFilterResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setLinkCapacityReportingCriteria(
            int32_t in_serial, int32_t in_hysteresisMs, int32_t in_hysteresisDlKbps,
            int32_t in_hysteresisUlKbps, const std::vector<int32_t>& in_thresholdsDownlinkKbps,
            const std::vector<int32_t>& in_thresholdsUplinkKbps,
            radio::AccessNetwork in_accessNetwork) override {
        if (mResp) mResp->setLinkCapacityReportingCriteriaResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setNetworkSelectionModeAutomatic(int32_t in_serial) override {
        if (mResp) mResp->setNetworkSelectionModeAutomaticResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setSignalStrengthReportingCriteria(
            int32_t in_serial,
            const std::vector<network::SignalThresholdInfo>& in_signalThresholdInfos) override {
        if (mResp) mResp->setSignalStrengthReportingCriteriaResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getUsageSetting(int32_t in_serial) override {
        if (mResp)
            mResp->getUsageSettingResponse(rspInfo(in_serial), network::UsageSetting::DATA_CENTRIC);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setUsageSetting(int32_t in_serial, network::UsageSetting in_usageSetting) override {
        if (mResp) mResp->setUsageSettingResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
};

namespace messaging = radio::messaging;

static std::vector<uint8_t> hexToBytes(const std::string& hex) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i + 1 < hex.size(); i += 2)
        out.push_back(static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    return out;
}

class RadioMessaging : public RadioMessagingBase {
    int mSlot;

    ::ndk::ScopedAStatus doSend(int32_t serial, const messaging::GsmSmsMessage& m, bool more) {
        std::vector<uint8_t> raw = m.smscPdu.empty() ? std::vector<uint8_t>{0} : hexToBytes(m.smscPdu);
        std::vector<uint8_t> tpdu = hexToBytes(m.pdu);
        raw.insert(raw.end(), tpdu.begin(), tpdu.end());

        int ref = 0, cause = -1;
        int rc = glue_sms_send(mSlot, raw.data(), raw.size(), &ref, &cause);
        messaging::SendSmsResult res;
        res.messageRef = ref;
        res.errorCode = rc ? cause : -1;
        RadioError err = RadioError::NONE;
        if (rc) err = rc < 0 ? RadioError::INTERNAL_ERR : RadioError::GENERIC_FAILURE;
        if (mResp) {
            if (more)
                mResp->sendSmsExpectMoreResponse(rspInfo(serial, err), res);
            else
                mResp->sendSmsResponse(rspInfo(serial, err), res);
        }
        return ::ndk::ScopedAStatus::ok();
    }

  public:
    explicit RadioMessaging(int slot) : mSlot(slot) {}

    void newSms(const uint8_t* pdu, int len) {
        if (mInd)
            mInd->newSms(RadioIndicationType::UNSOLICITED, std::vector<uint8_t>(pdu, pdu + len));
    }
    ::ndk::ScopedAStatus sendSms(int32_t in_serial, const messaging::GsmSmsMessage& in_message) override {
        return doSend(in_serial, in_message, false);
    }
    ::ndk::ScopedAStatus sendSmsExpectMore(int32_t in_serial,
                                           const messaging::GsmSmsMessage& in_message) override {
        return doSend(in_serial, in_message, true);
    }
    ::ndk::ScopedAStatus acknowledgeLastIncomingGsmSms(
            int32_t in_serial, bool in_success, messaging::SmsAcknowledgeFailCause in_cause) override {
        int rc = glue_sms_ack(mSlot, in_success);
        if (mResp)
            mResp->acknowledgeLastIncomingGsmSmsResponse(
                    rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus getSmscAddress(int32_t in_serial) override {
        char smsc[64];
        int rc = glue_get_smsc(mSlot, smsc, sizeof(smsc));
        if (mResp)
            mResp->getSmscAddressResponse(rspInfo(in_serial, rc ? RadioError::MODEM_ERR : RadioError::NONE),
                                          smsc);
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus reportSmsMemoryStatus(int32_t in_serial, bool in_available) override {
        if (mResp) mResp->reportSmsMemoryStatusResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setGsmBroadcastActivation(int32_t in_serial, bool in_activate) override {
        if (mResp) mResp->setGsmBroadcastActivationResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
    ::ndk::ScopedAStatus setGsmBroadcastConfig(
            int32_t in_serial, const std::vector<messaging::GsmBroadcastSmsConfigInfo>& in_configInfo) override {
        if (mResp) mResp->setGsmBroadcastConfigResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
};

class RadioVoice : public RadioVoiceBase {
    int mSlot;

    static RadioError voiceErr(int rc) {
        return rc ? RadioError::MODEM_ERR : RadioError::NONE;
    }

  public:
    explicit RadioVoice(int slot) : mSlot(slot) {}

    void callStateChanged() {
        if (mInd) mInd->callStateChanged(RadioIndicationType::UNSOLICITED);
    }

    void onUssd(int mode, const char* msg) {
        if (mInd)
            mInd->onUssd(RadioIndicationType::UNSOLICITED,
                         static_cast<voice::UssdModeType>(mode), msg ? msg : "");
    }

    ::ndk::ScopedAStatus getCurrentCalls(int32_t in_serial) override {
        voice_call raw[VOICE_MAX_CALLS];
        int n = voice_get_calls(mSlot, raw, VOICE_MAX_CALLS);
        std::vector<voice::Call> calls;
        calls.reserve(n);
        for (int i = 0; i < n; i++) {
            voice::Call c;
            c.state = raw[i].state;
            c.index = raw[i].id;
            c.toa = raw[i].number[0] == '+' ? 145 : 129;
            c.isMpty = raw[i].is_mpty;
            c.isMT = raw[i].is_mt;
            c.als = static_cast<int8_t>(raw[i].als);
            c.isVoice = raw[i].is_voice;
            c.isVoicePrivacy = false;
            c.number = raw[i].number;
            c.numberPresentation = raw[i].num_pres;
            c.namePresentation = voice::Call::PRESENTATION_UNKNOWN;
            c.audioQuality = voice::AudioQuality::UNSPECIFIED;
            calls.push_back(std::move(c));
        }
        if (mResp) mResp->getCurrentCallsResponse(rspInfo(in_serial), calls);
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus dial(int32_t in_serial, const voice::Dial& in_dialInfo) override {
        int rc = voice_dial(mSlot, in_dialInfo.address.c_str(), false);
        if (mResp) mResp->dialResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus emergencyDial(
            int32_t in_serial, const voice::Dial& in_dialInfo, int32_t,
            const std::vector<std::string>&, voice::EmergencyCallRouting, bool, bool) override {
        int rc = voice_dial(mSlot, in_dialInfo.address.c_str(), true);
        if (mResp) mResp->emergencyDialResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus acceptCall(int32_t in_serial) override {
        int rc = voice_answer(mSlot);
        if (mResp) mResp->acceptCallResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus hangup(int32_t in_serial, int32_t in_gsmIndex) override {
        int rc = voice_hangup(mSlot, in_gsmIndex);
        if (mResp) mResp->hangupConnectionResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus rejectCall(int32_t in_serial) override {
        int rc = voice_reject(mSlot);
        if (mResp) mResp->rejectCallResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus hangupWaitingOrBackground(int32_t in_serial) override {
        int rc = voice_hangup_waiting_or_bg(mSlot);
        if (mResp) mResp->hangupWaitingOrBackgroundResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus hangupForegroundResumeBackground(int32_t in_serial) override {
        int rc = voice_hangup_fg_resume_bg(mSlot);
        if (mResp)
            mResp->hangupForegroundResumeBackgroundResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus switchWaitingOrHoldingAndActive(int32_t in_serial) override {
        int rc = voice_switch_calls(mSlot);
        if (mResp) mResp->switchWaitingOrHoldingAndActiveResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus separateConnection(int32_t in_serial, int32_t in_gsmIndex) override {
        int rc = voice_separate(mSlot, in_gsmIndex);
        if (mResp) mResp->separateConnectionResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus conference(int32_t in_serial) override {
        int rc = voice_conference(mSlot);
        if (mResp) mResp->conferenceResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus getLastCallFailCause(int32_t in_serial) override {
        voice::LastCallFailCauseInfo info;
        info.causeCode = static_cast<voice::LastCallFailCause>(voice_get_last_fail_cause(mSlot));
        if (mResp) mResp->getLastCallFailCauseResponse(rspInfo(in_serial), info);
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus setMute(int32_t in_serial, bool in_enable) override {
        voice_set_mute(mSlot, in_enable);
        if (mResp) mResp->setMuteResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus getMute(int32_t in_serial) override {
        if (mResp) mResp->getMuteResponse(rspInfo(in_serial), voice_get_mute(mSlot));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus sendDtmf(int32_t in_serial, const std::string& in_s) override {
        int rc = voice_send_dtmf(mSlot, in_s.c_str());
        if (mResp) mResp->sendDtmfResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus sendBurstDtmf(int32_t in_serial, const std::string& in_dtmf, int32_t,
                                       int32_t) override {
        int rc = voice_send_dtmf(mSlot, in_dtmf.c_str());
        if (mResp) mResp->sendBurstDtmfResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus startDtmf(int32_t in_serial, const std::string& in_s) override {
        int rc = voice_start_dtmf(mSlot, in_s.empty() ? '\0' : in_s[0]);
        if (mResp) mResp->startDtmfResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus stopDtmf(int32_t in_serial) override {
        int rc = voice_stop_dtmf(mSlot);
        if (mResp) mResp->stopDtmfResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus sendUssd(int32_t in_serial, const std::string& in_ussd) override {
        int rc = voice_send_ussd(mSlot, in_ussd.c_str());
        if (mResp) mResp->sendUssdResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus cancelPendingUssd(int32_t in_serial) override {
        int rc = voice_cancel_ussd(mSlot);
        if (mResp) mResp->cancelPendingUssdResponse(rspInfo(in_serial, voiceErr(rc)));
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus getTtyMode(int32_t in_serial) override {
        if (mResp) mResp->getTtyModeResponse(rspInfo(in_serial), voice::TtyMode::OFF);
        return ::ndk::ScopedAStatus::ok();
    }

    ::ndk::ScopedAStatus setTtyMode(int32_t in_serial, voice::TtyMode) override {
        if (mResp) mResp->setTtyModeResponse(rspInfo(in_serial));
        return ::ndk::ScopedAStatus::ok();
    }
};

static std::shared_ptr<RadioSim> gSim[2];
static std::shared_ptr<RadioNetwork> gNetwork[2];
static std::shared_ptr<RadioMessaging> gMessaging[2];
static std::shared_ptr<RadioVoice> gVoice[2];

static void onCallStateChanged(int slot) {
    if (slot >= 0 && slot < 2 && gVoice[slot]) gVoice[slot]->callStateChanged();
}

static void onUssd(int slot, int mode, const char* msg) {
    if (slot >= 0 && slot < 2 && gVoice[slot]) gVoice[slot]->onUssd(mode, msg);
}

static void onNewSms(int slot, const uint8_t* pdu, int len) {
    if (slot >= 0 && slot < 2 && gMessaging[slot]) gMessaging[slot]->newSms(pdu, len);
}

static void onServing(int slot) {
    if (slot >= 0 && slot < 2 && gNetwork[slot]) gNetwork[slot]->servingChanged();
}

static void onSignal(int slot) {
    if (slot >= 0 && slot < 2 && gNetwork[slot]) gNetwork[slot]->signalChanged();
}

static void onSim(int slot) {
    if (slot >= 0 && slot < 2 && gSim[slot]) gSim[slot]->simChanged();
}

template <typename T>
static void addService(const std::shared_ptr<T>& svc, const std::string& instance) {
    std::string name = std::string(T::descriptor) + "/" + instance;
    binder_status_t st = AServiceManager_addService(svc->asBinder().get(), name.c_str());
    ALOGI("register %s: %d", name.c_str(), st);
}

int main() {
    static const glue_callbacks cb = {onServing, onSignal, onSim, onNewSms};
    static const voice_callbacks vcb = {onCallStateChanged, onUssd};

    gNumSlots = detectNumSlots();
    ABinderProcess_setThreadPoolMaxThreadCount(8);
    ALOGI("starting (%d slot%s), waiting for the modem", gNumSlots, gNumSlots > 1 ? "s" : "");
    glue_init(&cb, gNumSlots);
    data_call_prepare();
    voice_init(&vcb, gNumSlots);

    auto cfg = ndk::SharedRefBase::make<RadioConfig>();
    addService(cfg, "default");

    std::vector<std::shared_ptr<RadioModem>> modems;
    std::vector<std::shared_ptr<RadioData>> datas;

    for (int i = 0; i < gNumSlots; i++) {
        std::string slot = "slot" + std::to_string(i + 1);
        auto mdm = ndk::SharedRefBase::make<RadioModem>(i);
        gSim[i] = ndk::SharedRefBase::make<RadioSim>(i);
        gNetwork[i] = ndk::SharedRefBase::make<RadioNetwork>(i);
        auto data = ndk::SharedRefBase::make<RadioData>(i);
        gMessaging[i] = ndk::SharedRefBase::make<RadioMessaging>(i);
        gVoice[i] = ndk::SharedRefBase::make<RadioVoice>(i);

        addService(mdm, slot);
        addService(gSim[i], slot);
        addService(gNetwork[i], slot);
        addService(data, slot);
        addService(gMessaging[i], slot);
        addService(gVoice[i], slot);

        modems.push_back(mdm);
        datas.push_back(data);
    }

    ABinderProcess_startThreadPool();
    ABinderProcess_joinThreadPool();
    return 0;
}
