#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include "msg/motion_msg.h"
#include "esp_random.h"

// Single consumer (motion task). Other tasks may request a stop or a fresh
// permit, never write the active target or clear a fault directly.
namespace leap_guard {
constexpr int64_t kTimeoutUs = 200000;  // provisional test setting, NOT a measured stop time
constexpr int64_t kNeutralUs = 300000;
constexpr int64_t kPermitWindowUs = 2000000;
constexpr int64_t kMaxTickGapUs = 80000;
enum Reason : uint32_t { Boot, Ready, Enabled, Timeout, Invalid, LinkLost,
                         OtherSource, Emergency, Manual, ClockFault, QueueError };
struct Mailbox {
    std::atomic<uint32_t> trip{0}, challenge{0}, requested{0}, status{Boot};
    void inhibit(Reason why) {
        trip.store(why);
        challenge.store(0);
        requested.store(0);
    }
    bool request(uint32_t id) {
        if (!id || trip.load() || challenge.load()!=id) return false;
        uint32_t empty=0;
        return requested.compare_exchange_strong(empty,id);
    }
};
inline Mailbox& mailbox() { static Mailbox value; return value; }

inline bool valid(float vx,float vy,float wz) {
    // Conservative prototype envelope. Rejection is latched rather than clipped.
    return std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz) &&
           vx*vx+vy*vy <= 200.f*200.f && std::abs(wz)<=0.6f;
}

class Watchdog {
    int64_t previous_tick_=0, last_rx_=0, zero_since_=0, issued_=0, enabled_at_=0;
    uint32_t ticket_=0, previous_ticket_=0;
    unsigned zeros_=0;
    bool enabled_=false;
    MotionMsg active_{};
    void lock(Reason why) {
        enabled_=false;
        enabled_at_=last_rx_=zero_since_=issued_=0;
        zeros_=ticket_=0;
        active_={};
        mailbox().challenge.store(0);
        mailbox().requested.store(0);
        mailbox().status.store(why);
    }
public:
    const MotionMsg& target() const {return active_;}
    bool step(int64_t now, const MotionMsg *packet, bool emergency, bool override_active) {
        auto &m=mailbox();
        const int64_t prior=previous_tick_;
        previous_tick_=now;
        const auto alarm=static_cast<Reason>(m.trip.exchange(0));
        if (emergency || override_active || alarm!=Boot) {
            lock(emergency?Emergency:(override_active?OtherSource:alarm));
            return false;
        }
        if (now<=0 || (prior && (now<=prior || now-prior>=kMaxTickGapUs))) {
            lock(ClockFault); return false;
        }
        // Expire BEFORE considering a simultaneous new packet.
        if (last_rx_ && now-last_rx_>=kTimeoutUs) {lock(Timeout);return false;}
        if (ticket_ && now-issued_>=kPermitWindowUs) {lock(Timeout);return false;}
        if (packet) {
            const auto &v=*packet;
            if (v.source!=MOTION_SRC_MICROROS || v.control_mode!=0) {lock(OtherSource);return false;}
            if (v.rx_us<=last_rx_ || v.rx_us>now || now-v.rx_us>=kTimeoutUs ||
                !valid(v.target_vx,v.target_vy,v.target_wz)) {lock(Invalid);return false;}
            last_rx_=v.rx_us;
            const bool zero=v.target_vx==0 && v.target_vy==0 && v.target_wz==0;
            if (!enabled_) {
                if (!zero) {lock(Invalid);return false;}
                if (!zero_since_) zero_since_=v.rx_us;
                ++zeros_;
                if (zeros_>=4 && last_rx_-zero_since_>=kNeutralUs && !ticket_) {
                    uint32_t nonce=esp_random();
                    if (nonce && nonce!=previous_ticket_) {
                        previous_ticket_=ticket_=nonce;issued_=now;
                        m.status.store(Ready);
                        m.challenge.store(nonce);
                    }
                }
            } else {
                if (v.rx_us<=enabled_at_) {lock(Invalid);return false;}
                active_=v;
            }
        }
        const uint32_t req=m.requested.exchange(0);
        if (!enabled_ && ticket_ && req==ticket_ && !m.trip.load() &&
            m.challenge.exchange(0)==ticket_) {
            ticket_=0;enabled_at_=now;enabled_=true;
            active_={};m.status.store(Enabled);
            return false; // activation by itself must never request motion
        }
        return enabled_ && !m.trip.load() && active_.source==MOTION_SRC_MICROROS;
    }
};
} // namespace leap_guard
