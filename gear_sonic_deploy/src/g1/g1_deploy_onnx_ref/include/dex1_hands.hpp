/**
 * @file dex3_hands.hpp
 * @brief Driver for the Unitree Dex3 robotic hands (left + right).
 *
 * Dex3Hands manages two 7-DOF Dex3 hands via the Unitree DDS channel API.
 * It provides:
 *  - Thread-safe command and state buffers (via DataBuffer).
 *  - `writeOnce()` – called at the user's cadence to publish smoothed
 *    commands with delta-q clamping and close-ratio limiting.
 *  - Convenience helpers: `open()`, `close()`, `hold()`, `stop()`.
 *  - Per-joint or all-joint command setters.
 *
 * ## Close-Ratio Limiting
 *
 * A runtime-adjustable `max_close_ratio_` (range [0.2, 1.0]) limits how
 * far the fingers can close.  1.0 allows full closure; 0.2 keeps them
 * mostly open.  Controlled via `--max-close-ratio` CLI arg and X/C keys.
 *
 * ## Smoothing
 *
 * Each `writeOnce()` call clamps the per-joint position delta to
 * `MAX_DELTA_Q = 0.25` rad relative to the last known state, preventing
 * sudden jumps.
 *
 * ## DDS Topics
 *
 *   Direction | Left hand             | Right hand
 *   ----------|-----------------------|------------------------
 *   Command   | rt/dex3/left/cmd      | rt/dex3/right/cmd
 *   State     | rt/dex3/left/state    | rt/dex3/right/state
 */

#ifndef DEX1_HANDS_HPP
#define DEX1_HANDS_HPP

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <iostream>

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "utils.hpp"

static constexpr int VR_HAND_DIM = 7;
static constexpr int LeftDex1_1 = 31;
static constexpr int RightDex1_1 = 33;

/**
 * @class Dex3Hands
 * @brief Manages two Unitree Dex3 hands (left + right) over DDS channels.
 *
 * Does not run its own thread – the owning class calls `writeOnce()` at the
 * desired cadence from the command-writer thread.
 */
class Dex1Hands
{
public:
    Dex1Hands() = default;

    // Initializes channels for both hands. If networkInterface is empty, skips ChannelFactory init.
    void initialize(const std::string &networkInterface)
    {
        if (!networkInterface.empty())
        {
            unitree::robot::ChannelFactory::Instance()->Init(0, networkInterface.c_str());
        }

        // Left hand
        left_.subscriber.reset(new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>("rt/lowstate"));
        left_.subscriber->InitChannel(
            [this](const void *message) { this->onState(true, message); }, 1);

        // Right hand
        right_.subscriber.reset(new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>("rt/lowstate"));
        right_.subscriber->InitChannel(
            [this](const void *message) { this->onState(false, message); }, 1);
    }

    // Set max close ratio at runtime (bounded to [0.2, 1.0])
    void SetMaxCloseRatio(double ratio) {
        max_close_ratio_ = std::max(0.2, std::min(1.0, ratio));
    }
    
    // Get current max close ratio
    double GetMaxCloseRatio() const { return max_close_ratio_; }

    // Returns a snapshot of the latest state for the requested hand.
    std::shared_ptr<const unitree_hg::msg::dds_::LowState_> getState(bool is_left) const
    {
        const HandCtx &ctx = is_left ? left_ : right_;
        return ctx.state_buffer.GetDataWithTime().data;
    }

    // Optional: access DataBuffer results directly to detect missing data
    TimestampedData<unitree_hg::msg::dds_::LowState_> getStateWithTime(bool is_left) const
    {
        const HandCtx &ctx = is_left ? left_ : right_;
        return ctx.state_buffer.GetDataWithTime();
    }

    // Returns a snapshot of the current command buffer for the requested hand.
    std::shared_ptr<const double> getCommand(bool is_left) const
    {
        const HandCtx &ctx = is_left ? left_ : right_;
        return ctx.cmd_buffer.GetDataWithTime().data;
    }

    TimestampedData<double> getCommandWithTime(bool is_left) const
    {
        const HandCtx &ctx = is_left ? left_ : right_;
        return ctx.cmd_buffer.GetDataWithTime();
    }

    // Perform one publish tick; call this at your own cadence from the main class/thread.
    std::optional<double> getDesired(bool is_left)
    {
	    if (is_left) {
	    	const auto cmdPtr = left_.cmd_buffer.GetDataWithTime().data;
            	const auto statePtr = left_.state_buffer.GetDataWithTime().data;	
		if (cmdPtr) {
			double desired_q = *cmdPtr;
			desired_q = clip(desired_q, max_close_ratio_);
			if (statePtr && static_cast<int>(statePtr->motor_state().size()) >= std::max(LeftDex1_1, RightDex1_1)) {
				const double current_q = statePtr->motor_state()[LeftDex1_1].q();
				return clamp(desired_q, current_q);
			}
		}
	    }else {
	    	const auto cmdPtr = right_.cmd_buffer.GetDataWithTime().data;
            	const auto statePtr = right_.state_buffer.GetDataWithTime().data;
		if (cmdPtr) {
			double desired_q = *cmdPtr;
                        desired_q = clip(desired_q, max_close_ratio_);
			if (statePtr && static_cast<int>(statePtr->motor_state().size()) >= std::max(LeftDex1_1, RightDex1_1)) {
                                const double current_q = statePtr->motor_state()[RightDex1_1].q();
                                return clamp(desired_q, current_q);
                        }
		}
	    }
	    return std::nullopt;
    }

    // Convenience: set all joints' q, and optionally per-joint dq/kp/kd/tau arrays.
    void setAllJointsCommand(bool is_left,
                             const std::array<double, VR_HAND_DIM> &q,
                             std::optional<std::array<double, VR_HAND_DIM>> dq = std::nullopt,
                             std::optional<std::array<double, VR_HAND_DIM>> kp = std::nullopt,
                             std::optional<std::array<double, VR_HAND_DIM>> kd = std::nullopt,
                             std::optional<std::array<double, VR_HAND_DIM>> tau = std::nullopt)
    {
	HandCtx &ctx = is_left ? left_ : right_;
	double val = 0.0;
    	auto data_ptr = ctx.cmd_buffer.GetDataWithTime().data;
    	if (data_ptr) {
        	val = *data_ptr;
    	}
	bool allZero = true;
	double maxVal = 0.0;

    	for (int i = 0; i < VR_HAND_DIM; ++i)
    	{
        	if (std::fabs(q[i]) > 1e-6)
            	allZero = false;

        	if (std::fabs(q[i]) > std::fabs(maxVal))
            	maxVal = std::fabs(q[i]);
    	}

    	if (allZero)
        	val = 1.0 * MAX_LIMITS;
	else if (maxVal >= 1.5)
        	val = 0.0;
	else
		val = (1.0-maxVal/1.5) * MAX_LIMITS;

	ctx.cmd_buffer.SetData(val);
    }

    // Quick helper: STOP - relax all joints (timeout=1, zero gains/vel/torque/pos like example)
    void stop(bool is_left) {}

    // Quick helper: HOLD - hold current pose with gains (default kp=1.5, kd=0.1, dq=0, tau=0)
    void hold(bool is_left, double kp = 1.5, double kd = 0.1) {}

    // Quick helper: CLOSE - move to mid-range pose (per Unitree example) with gains
    void close(bool is_left, double kp = 1.5, double kd = 0.1) {}

    // Quick helper: OPEN - move to open pose using per-joint 0 with gains
    void open(bool is_left, double kp = 1.5, double kd = 0.1) {}

private:
    struct HandCtx
    {
        unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> subscriber;

        DataBuffer<unitree_hg::msg::dds_::LowState_> state_buffer;
	DataBuffer<double> cmd_buffer;
    };

    void onState(bool is_left, const void *message)
    {
        HandCtx &ctx = is_left ? left_ : right_;
        const auto *incoming = static_cast<const unitree_hg::msg::dds_::LowState_ *>(message);
	ctx.state_buffer.SetData(*incoming);
    }

    // Clip desired_q to prevent closing beyond MAX_CLOSE_RATIO (e.g., 0.05 = 95% open, 5% closed)
    // q=0 is fully open, so we clip to prevent q from being more closed than MAX_CLOSE_RATIO * limit
    // Allow range: fully open (q=0) to 95% open (MAX_CLOSE_RATIO * limit)
    static double clip(double desired_q, double MAX_CLOSE_RATIO)
    {
        // Calculate the maximum allowed closed position (95% open = 5% closed)
        double q_max = MAX_CLOSE_RATIO * MAX_LIMITS;
        double q_min = MAX_CLOSE_RATIO * MIN_LIMITS; 
       
	if (desired_q > q_max)
		return q_max;
	else if (desired_q < q_min)
		return q_min;
	else
		return desired_q;
    }

    static double clamp(double desired_q, double current_q)
    {
    	constexpr double MAX_DELTA_Q = 0.25;
        const double delta = desired_q - current_q;

        // Clamp delta to [-MAX_DELTA_Q, +MAX_DELTA_Q]
        const double clamped_delta = std::max(-MAX_DELTA_Q, std::min(MAX_DELTA_Q, delta));
	return current_q + clamped_delta;
    }

    // no internal thread; main class owns timing

    HandCtx left_;
    HandCtx right_;
    
    // Runtime adjustable max close ratio (default 1.0 = fully closed allowed)
    // Bounded to [0.2, 1.0] - higher values allow more closing
    // Use --max-close-ratio arg to set initial limit, X/C keys to adjust at runtime
    double max_close_ratio_ = 1.0;

    // Limits taken from Unitree example for test "close" pose
    static constexpr double MAX_LIMITS = 5.4;
    static constexpr double MIN_LIMITS = 0.0;
};

#endif // DEX1_HANDS_HPP
