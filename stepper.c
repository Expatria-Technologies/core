/*
  stepper.c - stepper motor driver: executes motion plans using stepper motors

  Part of grblHAL

  Copyright (c) 2016-2026 Terje Io
  Copyright (c) 2011-2016 Sungeun K. Jeon for Gnea Research LLC
  Copyright (c) 2009-2011 Simen Svale Skogsrud

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "hal.h"
#include "protocol.h"
#include "state_machine.h"

//#define MINIMIZE_PROBE_OVERSHOOT

//#include "debug.h"

//! \cond

// Some useful constants.
#define DT_SEGMENT (1.0f / (ACCELERATION_TICKS_PER_SECOND * 60.0f)) // min/segment
#define REQ_MM_INCREMENT_SCALAR 1.25f

typedef union {
    uint8_t flags;
    struct {
        uint8_t velocity_profile   :1,
                hold_partial_block :1,
                parking            :1,
                decel_override     :1,
                unassigned         :4;
    };
} prep_flags_t;

static bool stepping = false;

// Holds the planner block Bresenham algorithm execution data for the segments in the segment
// buffer. Normally, this buffer is partially in-use, but, for the worst case scenario, it will
// never exceed the number of accessible stepper buffer segments (SEGMENT_BUFFER_SIZE-1).
// NOTE: This data is copied from the prepped planner blocks so that the planner blocks may be
// discarded when entirely consumed and completed by the segment buffer. Also, AMASS alters this
// data for its own use.
DCRAM static st_block_t st_block_buffer[SEGMENT_BUFFER_SIZE - 1];

// Primary stepper segment ring buffer. Contains small, short line segments for the stepper
// algorithm to execute, which are "checked-out" incrementally from the first block in the
// planner buffer. Once "checked-out", the steps in the segments buffer cannot be modified by
// the planner, where the remaining planner block steps still can.
DCRAM static struct {
    volatile segment_t *head;
    volatile segment_t *tail;
    segment_t segments[SEGMENT_BUFFER_SIZE];
} segment_buffer;

#if MAX_AMASS_LEVEL > 1

static struct {
    uint32_t level[MAX_AMASS_LEVEL];
} amass;

#endif

// Stepper ISR data struct. Contains the running data for the main stepper ISR.
static stepper_t st = {};

// Used for blocking new segments being added to the seqment buffer until deceleration starts
// when fast stop is called for. TODO: it is likely that this flag can be removed - more testing required.
static volatile bool exec_fast_hold = false;

// Stepper timer ticks per minute
static float cycles_per_min;

// Pointers for the step segment being prepped from the planner buffer. Accessed only by the
// main program. Pointers may be planning segments or planner blocks ahead of what being executed.
static plan_block_t *pl_block;      // Pointer to the planner block being prepped
static st_block_t *st_prep_block;   // Pointer to the stepper block data being prepped
static st_block_t st_hold_block;    // Copy of stepper block data for block put on hold during parking

#if ENABLE_JERK_ACCELERATION
// Speed limit ahead of the segment being prepped.
typedef struct {
    float mm;    // Limit position measured from the end of the current block (mm), negative if beyond it.
    float speed; // Speed limit at that position (mm/min).
    bool settle; // Acceleration has to be zero at that position, set when lower axis limits apply from there on.
} jerk_limit_t;

// How the list of limits ahead ends.
typedef enum {
    JerkEnd_None = 0, // Not at the end yet, blocks further ahead have not been looked at.
    JerkEnd_Buffer,   // End of the planner buffer.
    JerkEnd_Group,    // Next block has lower axis limits or a trapezoidal profile.
    JerkEnd_Full      // No room for more limits.
} jerk_end_t;

typedef struct {
    plan_block_t *block;    // Block the limit is at the entry of.
    float mm;               // Distance from the end of the current block (mm).
    float speed;            // (mm/min)
} jerk_ahead_limit_t;

#define JERK_MAX_LIMITS 12 // Max number of speed limits tracked, if there are more a stop is planned at the last one.
#define JERK_MAX_GROUPS 6  // Max number of consecutive groups of blocks with falling axis limits tracked.
#define JERK_MAX_REUSE 32  // Max number of blocks the list of limits is carried over, bounds accumulated round-off.
#define JERK_MM_TOLERANCE 1e-4f // Tolerance for meeting limits (mm).
#define JERK_MIN_STEP (DT_SEGMENT * 1e-4f) // Shortest sub-step (min), ensures time always advances.

// List of successively lower speed limits ahead, kept between segments and blocks.
typedef struct {
    plan_block_t *block;    // Block the list starts from, NULL if the list is not valid.
    uint32_t block_num;     // and its number.
    plan_block_t *last;     // Last block in the planner buffer when the list was updated.
    plan_block_t *scanned;  // Last block looked at.
    float mm;               // Distance from the end of the first block to the end of the last block looked at (mm).
    float amax, jerk;       // Levels the list is valid for.
    float speed;            // Only limits below this speed are in the list (mm/min).
    float end_speed;        // Speed limit at the end of the last block looked at, valid when end is set (mm/min).
    jerk_end_t end;
    bool open;              // Blocks added later may change end_speed.
    uint_fast8_t reused;    // Number of blocks the list has been carried over.
    uint_fast8_t n;
    jerk_ahead_limit_t limit[JERK_MAX_LIMITS - 1];
} jerk_ahead_t;
#endif

// Segment preparation data struct. Contains all the necessary information to compute new segments
// based on the current executing planner block.
DCRAM static struct {
    prep_flags_t recalculate;
    ramp_type_t ramp_type;      // Current segment ramp state
#if ENABLE_JERK_ACCELERATION
    bool jerk;                  // Current block is jerk limited.
    bool braking;               // Braking toward brake_limit.
    bool hold;                  // Feed hold stop point (hold_mm) is set.
    float accel;                // Acceleration at the end of the segment buffer (mm/min^2), negative when decelerating.
    float hold_mm;              // Feed hold stop point, measured from the end of the current block (mm).
    float amax;                 // Acceleration limit used for the current block (mm/min^2).
    float jmax;                 // Jerk limit used for the current block (mm/min^3).
    jerk_limit_t brake_limit;
    uint32_t block_num;         // Incremented for each block loaded.
    jerk_ahead_t ahead[2];      // Limits ahead, for the levels of the current block and for those carried over from the previous.
#endif
    float dt_remainder;
    uint32_t steps_remaining;
    float steps_per_mm;
    float req_mm_increment;

    st_block_t *last_st_block;
    uint32_t last_steps_remaining;
    float last_steps_per_mm;
    float last_dt_remainder;

    float mm_complete;      // End of velocity profile from end of current planner block in (mm).
                            // NOTE: This value must coincide with a step(no mantissa) when converted.
    float current_speed;    // Current speed at the end of the segment buffer (mm/min)
    float maximum_speed;    // Maximum speed of executing block. Not always nominal speed. (mm/min)
    float exit_speed;       // Exit speed of executing block (mm/min)
#ifdef KINEMATICS_API
    float rate_multiplier;  // Rate multiplier of executing block.
#endif
    float accelerate_until; // Acceleration ramp end measured from end of block (mm)
    float decelerate_after; // Deceleration ramp start measured from end of block (mm)
    float target_position;  //
    float target_feed;      //
    float inv_feedrate;     // Used by PWM laser mode to speed up segment calculations.
    float current_spindle_rpm;
} prep;

//! \endcond

//DCRAM static st_prep_t prep;

#ifdef JERK_LOG

jlog_t jlog;

static status_code_t jlog_out (sys_state_t state, char *args)
{
    uint32_t idx;

    hal.stream.write("[JLOG:");
    hal.stream.write(trim_float(ftoa(jlog.max_accel, 6)));
    hal.stream.write(",");
    hal.stream.write(trim_float(ftoa(jlog.accel, 6)));
    hal.stream.write(",");
    hal.stream.write(trim_float(ftoa(jlog.jerk, 6)));
    hal.stream.write("]" ASCII_EOL);

    for(idx = 0; idx < jlog.idx; idx++) {
        hal.stream.write("[");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].s0, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].s, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].v0, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].v, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].a0, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].da, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].t, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].v, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].mm_remaining, 6)));
        hal.stream.write(",");
        hal.stream.write(trim_float(ftoa(jlog.data[idx].time_var, 6)));
        hal.stream.write("]" ASCII_EOL);
    }

    return Status_OK;
}

#endif

extern void gc_output_message (void *message);

/*    BLOCK VELOCITY PROFILE DEFINITION
          __________________________
         /|                        |\     _________________         ^
        / |                        | \   /|               |\        |
       /  |                        |  \ / |               | \       s
      /   |                        |   |  |               |  \      p
     /    |                        |   |  |               |   \     e
    +-----+------------------------+---+--+---------------+----+    e
    |               BLOCK 1            ^      BLOCK 2          |    d
                                       |
                  time ----->      EXAMPLE: Block 2 entry speed is at max junction velocity

  The planner block buffer is planned assuming constant acceleration velocity profiles and are
  continuously joined at block junctions as shown above. However, the planner only actively computes
  the block entry speeds for an optimal velocity plan, but does not compute the block internal
  velocity profiles. These velocity profiles are computed ad-hoc as they are executed by the
  stepper algorithm and consists of only 7 possible types of profiles: cruise-only, cruise-
  deceleration, acceleration-cruise, acceleration-only, deceleration-only, full-trapezoid, and
  triangle(no cruise).

                                        maximum_speed (< nominal_speed) ->  +
                    +--------+ <- maximum_speed (= nominal_speed)          /|\
                   /          \                                           / | \
 current_speed -> +            \                                         /  |  + <- exit_speed
                  |             + <- exit_speed                         /   |  |
                  +-------------+                     current_speed -> +----+--+
                   time -->  ^  ^                                           ^  ^
                             |  |                                           |  |
                decelerate_after(in mm)                             decelerate_after(in mm)
                    ^           ^                                           ^  ^
                    |           |                                           |  |
                accelerate_until(in mm)                             accelerate_until(in mm)

  The step segment buffer computes the executing block velocity profile and tracks the critical
  parameters for the stepper algorithm to accurately trace the profile. These critical parameters
  are shown and defined in the above illustration.
*/

//


// Callback from delay to deenergize steppers after movement, might been cancelled
FLASHMEM void st_deenergize (void *data)
{
    if(sys.steppers_deenergize) {
        hal.stepper.enable(settings.steppers.energize, true);
        sys.steppers_deenergize = false;
    }
}

// Stepper state initialization. Cycle should only start if the st.cycle_start flag is
// enabled. Startup init and limits call this function but shouldn't start the cycle.
FLASHMEM void st_wake_up (void)
{
    // Initialize stepper data to ensure first ISR call does not step and
    // cancel any pending steppers deenergize
    //st.exec_block = NULL;
    stepping = true;
    st.dir_out.bits = 0;
    sys.steppers_deenergize = false;

    hal.stepper.go_idle(true); // Reset step & dir outputs

    if(!sys.steppers_enabled && settings.stepper_enable_delay) {
        hal.stepper.enable((axes_signals_t){AXES_BITMASK}, false);
        hal.delay_ms(settings.stepper_enable_delay, NULL);
    }

    hal.stepper.wake_up();
}

// Stepper shutdown
ISR_CODE void ISR_FUNC(st_go_idle)(void)
{
    // Disable Stepper Driver Interrupt. Allow Stepper Port Reset Interrupt to finish, if active.

    sys_state_t state = state_get();

    stepping = false;
    hal.stepper.go_idle(false);

    task_delete(plan_sync_velocity, NULL);

    // Set stepper driver idle state, disabled or enabled, depending on settings and circumstances.
    if(((settings.steppers.idle_lock_time != 255) || sys.rt_exec_alarm || state == STATE_SLEEP) && state != STATE_HOMING) {
        if(settings.steppers.idle_lock_time == 0 || state == STATE_SLEEP)
            hal.stepper.enable((axes_signals_t){0}, true);
        else {
            // Force stepper dwell to lock axes for a defined amount of time to ensure the axes come to a complete
            // stop and not drift from residual inertial forces at the end of the last movement.
            task_delete(st_deenergize, NULL); // Cancel any pending steppers deenergize task
            sys.steppers_deenergize = task_add_delayed(st_deenergize, NULL, settings.steppers.idle_lock_time);
        }
    } else
        hal.stepper.enable(settings.steppers.idle_lock_time == 255 ? (axes_signals_t){AXES_BITMASK} : settings.steppers.energize, true);
}

// Set synced I/O outputs
FLASHMEM static void ioport_out (void *data)
{
    output_command_t *cmd = data;

    do {
        if(cmd->is_digital)
            ioport_digital_out(cmd->port, cmd->value != 0.0f);
        else
            ioport_analog_out(cmd->port, cmd->value);
    } while((cmd = cmd->next));

    gc_clear_output_commands(data);
}

bool st_is_stepping (void)
{
    return stepping && st.exec_block;
}

#if ENABLE_BACKLASH_COMPENSATION

static axes_signals_t dir_out_last = {};

void st_set_backlash_dir (axes_signals_t dir)
{
    dir_out_last = dir;
}

axes_signals_t st_last_dir (void)
{
    return dir_out_last;
}

#endif

#if SPINDLE_SYNC_ENABLE

typedef struct {
    float prev_pos;                 // Target position of previous segment
    float steps_per_mm;             // Steps per mm for current block
    float programmed_rate;          // Programmed feed in mm/rev for current block
    int32_t min_cycles_per_tick;    // Minimum cycles per tick for PID loop
    uint_fast8_t segment_id;        // Used for detecting start of new segment
    pidf_t pid;                     // PID data for position
    stepper_pulse_start_ptr stepper_pulse_start; // Driver pulse function to restore after spindle sync move is completed
#ifdef PID_LOG
//    int32_t log[PID_LOG];
//    int32_t pos[PID_LOG];
#endif
} spindle_sync_t;

static spindle_sync_t spindle_tracker;
static on_settings_changed_ptr on_settings_changed = NULL;

FLASHMEM void st_spindle_sync_cfg (settings_t *settings, settings_changed_flags_t changed)
{
    if(!on_settings_changed) {
        on_settings_changed = grbl.on_settings_changed;
        grbl.on_settings_changed = st_spindle_sync_cfg;
    } else
        on_settings_changed(settings, changed);

    spindle_tracker.min_cycles_per_tick = hal.f_step_timer / (uint32_t)(settings->axis[Z_AXIS].max_rate * settings->axis[Z_AXIS].steps_per_mm / 60.0f);

    // hal.driver_cap.spindle_encoder ?? check?
    if((hal.driver_cap.spindle_sync = !!hal.spindle_data.get &&
                                       (!hal.driver_cap.spindle_encoder || settings->spindle.ppr > 0)) &&
                                         pidf_config_changed(&spindle_tracker.pid, &settings->position.pid))
        pidf_init(&spindle_tracker.pid, &settings->position.pid);
}

// Spindle sync version of pulse_start: inserted in front of driver version during synced motion.
// Reverts back to driver version when spindle synchronized motion is finished.
// Adjusts segment time based on difference between the actual and calculated position.
ISR_CODE static void st_spindle_sync_out (stepper_t *stepper)
{
    static bool sync = false;
    static float block_start;

    if(stepper->new_block) {
        if(!stepper->exec_segment->spindle_sync) {
            hal.stepper.pulse_start = spindle_tracker.stepper_pulse_start;
            hal.stepper.pulse_start(stepper);
            return;
        }
        sync = true;
        spindle_tracker.programmed_rate = stepper->exec_block->programmed_rate;
        spindle_tracker.steps_per_mm = stepper->exec_block->steps_per_mm;
        spindle_tracker.segment_id = 0;
        spindle_tracker.prev_pos = 0.0f;
        block_start = stepper->exec_block->spindle->get_data(SpindleData_AngularPosition)->angular_position * spindle_tracker.programmed_rate;
        pidf_reset(&spindle_tracker.pid);
#ifdef PID_LOG
        sys.pid_log.idx = 0;
        sys.pid_log.setpoint = 100.0f;
#endif
    }

    if(stepper->step_out.bits || stepper->new_block)
        spindle_tracker.stepper_pulse_start(stepper);

    if(spindle_tracker.segment_id != stepper->exec_segment->id) {

        spindle_tracker.segment_id = stepper->exec_segment->id;

        if(!stepper->new_block) {  // adjust this segments total time for any positional error since last segment

            float actual_pos;

            if(stepper->exec_segment->cruising) {

                float dt = (float)hal.f_step_timer / (float)(stepper->exec_segment->cycles_per_tick * stepper->exec_segment->n_step);
                actual_pos = stepper->exec_block->spindle->get_data(SpindleData_AngularPosition)->angular_position * spindle_tracker.programmed_rate;

                if(sync) {
                    spindle_tracker.pid.sample_rate_prev = dt;
//                    spindle_tracker.block_start += (actual_pos - spindle_tracker.block_start) - spindle_tracker.prev_pos;
//                    spindle_tracker.block_start += spindle_tracker.prev_pos;
                    sync = false;
                }

                actual_pos -= block_start;
                int32_t step_delta = (int32_t)(pidf(&spindle_tracker.pid, spindle_tracker.prev_pos, actual_pos, dt) * spindle_tracker.steps_per_mm);
                int32_t ticks = (((int32_t)stepper->step_count + step_delta) * (int32_t)stepper->exec_segment->cycles_per_tick) / (int32_t)stepper->step_count;

                stepper->exec_segment->cycles_per_tick = (uint32_t)max(ticks, spindle_tracker.min_cycles_per_tick >> stepper->amass_level);

                hal.stepper.cycles_per_tick(stepper->exec_segment->cycles_per_tick);
           } else
                actual_pos = spindle_tracker.prev_pos;

#ifdef PID_LOG
            if(sys.pid_log.idx < PID_LOG) {

                sys.pid_log.target[sys.pid_log.idx] = spindle_tracker.prev_pos;
                sys.pid_log.actual[sys.pid_log.idx] = actual_pos; // - spindle_tracker.prev_pos;

            //    spindle_tracker.log[sys.pid_log.idx] = STEPPER_TIMER->BGLOAD << stepper->amass_level;
            //    spindle_tracker.pos[sys.pid_log.idx] = stepper->exec_segment->cycles_per_tick  stepper->amass_level;
            //    spindle_tracker.pos[sys.pid_log.idx] = stepper->exec_segment->cycles_per_tick * stepper->step_count;
            //    STEPPER_TIMER->BGLOAD = STEPPER_TIMER->LOAD;

             //   spindle_tracker.pos[sys.pid_log.idx] = spindle_tracker.prev_pos;

                sys.pid_log.idx++;
            }
#endif
        }

        spindle_tracker.prev_pos = stepper->exec_segment->target_position;
    }
}

#endif // SPINDLE_SYNC_ENABLE

/* "The Stepper Driver Interrupt" - This timer interrupt is the workhorse of grblHAL. grblHAL employs
   the venerable Bresenham line algorithm to manage and exactly synchronize multi-axis moves.
   Unlike the popular DDA algorithm, the Bresenham algorithm is not susceptible to numerical
   round-off errors and only requires fast integer counters, meaning low computational overhead
   and maximizing the microcontrollers capabilities. However, the downside of the Bresenham algorithm
   is, for certain multi-axis motions, the non-dominant axes may suffer from un-smooth step
   pulse trains, or aliasing, which can lead to strange audible noises or shaking. This is
   particularly noticeable or may cause motion issues at low step frequencies (0-5kHz), but
   is usually not a physical problem at higher frequencies, although audible.
     To improve Bresenham multi-axis performance, grblHAL uses what we call an Adaptive Multi-Axis
   Step Smoothing (AMASS) algorithm, which does what the name implies. At lower step frequencies,
   AMASS artificially increases the Bresenham resolution without effecting the algorithm's
   innate exactness. AMASS adapts its resolution levels automatically depending on the step
   frequency to be executed, meaning that for even lower step frequencies the step smoothing
   level increases. Algorithmically, AMASS is achieved by a simple bit-shifting of the Bresenham
   step count for each AMASS level. For example, for a Level 1 step smoothing, we bit shift
   the Bresenham step event count, effectively multiplying it by 2, while the axis step counts
   remain the same, and then double the stepper ISR frequency. In effect, we are allowing the
   non-dominant Bresenham axes step in the intermediate ISR tick, while the dominant axis is
   stepping every two ISR ticks, rather than every ISR tick in the traditional sense. At AMASS
   Level 2, we simply bit-shift again, so the non-dominant Bresenham axes can step within any
   of the four ISR ticks, the dominant axis steps every four ISR ticks, and quadruple the
   stepper ISR frequency. And so on. This, in effect, virtually eliminates multi-axis aliasing
   issues with the Bresenham algorithm and does not significantly alter grblHAL's performance, but
   in fact, more efficiently utilizes unused CPU cycles overall throughout all configurations.
     AMASS retains the Bresenham algorithm exactness by requiring that it always executes a full
   Bresenham step, regardless of AMASS Level. Meaning that for an AMASS Level 2, all four
   intermediate steps must be completed such that baseline Bresenham (Level 0) count is always
   retained. Similarly, AMASS Level 3 means all eight intermediate steps must be executed.
   Although the AMASS Levels are in reality arbitrary, where the baseline Bresenham counts can
   be multiplied by any integer value, multiplication by powers of two are simply used to ease
   CPU overhead with bitshift integer operations.
     This interrupt is simple and dumb by design. All the computational heavy-lifting, as in
   determining accelerations, is performed elsewhere. This interrupt pops pre-computed segments,
   defined as constant velocity over n number of steps, from the step segment buffer and then
   executes them by pulsing the stepper pins appropriately via the Bresenham algorithm. This
   ISR is supported by The Stepper Port Reset Interrupt which it uses to reset the stepper port
   after each pulse. The bresenham line tracer algorithm controls all stepper outputs
   simultaneously with these two interrupts.

   NOTE: This interrupt must be as efficient as possible and complete before the next ISR tick.
   NOTE: This ISR expects at least one step to be executed per segment.
*/

//! \cond

ISR_CODE void ISR_FUNC(stepper_driver_interrupt_handler)(void)
{
    static uint32_t cycles_per_tick = 0;
#if ENABLE_BACKLASH_COMPENSATION
    static bool backlash_motion;
#endif

    // Start a step pulse when there is a block to execute.
    if(st.exec_block) {

#if SPINDLE_SYNC_ENABLE
        if(st.new_block && st.exec_segment->spindle_sync && hal.stepper.pulse_start != st_spindle_sync_out) {
            spindle_tracker.stepper_pulse_start = hal.stepper.pulse_start;
            hal.stepper.pulse_start = st_spindle_sync_out;
        }
#endif
#if ENABLE_BACKLASH_COMPENSATION
        if(st.new_block && st.dir_out.bits != dir_out_last.bits)
            dir_out_last = st.dir_out;
#endif
        hal.stepper.pulse_start(&st);

        st.new_block = false;

        if(st.step_count == 0) // Segment is complete. Discard current segment.
            st.exec_segment = NULL;
    }

    // If there is no step segment, attempt to pop one from the stepper buffer
    if(st.exec_segment == NULL) {
        // Anything in the buffer? If so, load and initialize next step segment.
        if(segment_buffer.tail != segment_buffer.head) {

            // Initialize new step segment.
            st.exec_segment = (segment_t *)segment_buffer.tail;

            // Initialize step segment timing per step.
            if(st.exec_segment->cycles_per_tick != cycles_per_tick)
                hal.stepper.cycles_per_tick((cycles_per_tick = st.exec_segment->cycles_per_tick));

            //  Load number of steps to execute.
            st.step_count = st.exec_segment->n_step; // NOTE: Can sometimes be zero when moving slow.

            // If the new segment starts a new planner block, initialize stepper variables and counters.
            if(st.exec_block != st.exec_segment->exec_block) {

                if((st.dir_changed.bits = st.dir_out.bits ^ st.exec_segment->exec_block->direction.bits))
                    st.dir_out = st.exec_segment->exec_block->direction;

                if(st.exec_block != NULL && st.exec_block->offset_id != st.exec_segment->exec_block->offset_id)
                    report_add_realtime(Report_WCO|Report_ForceWCO);

                st.exec_block = st.exec_segment->exec_block;
                st.step_event_count = st.exec_block->step_event_count;
                st.new_block = true;
#if ENABLE_BACKLASH_COMPENSATION
                backlash_motion = st.exec_block->backlash_motion;
#endif

                if(st.exec_block->overrides.sync)
                    sys.override.control = st.exec_block->overrides;

                // Execute output commands to be synchronized with motion in the foreground
                if(st.exec_block->output_commands) {
                    task_add_immediate(ioport_out, (void *)st.exec_block->output_commands);
                    st.exec_block->output_commands = NULL;
                }

                // Enqueue any message to be printed (by foreground process)
                if(st.exec_block->message) {
                    task_add_immediate(gc_output_message, st.exec_block->message);
                    st.exec_block->message = NULL;
                }

                // Initialize Bresenham line and distance counters
                if(st.exec_block != st.resume_block)
                    st.counter.x = st.counter.y = st.counter.z
                    #ifdef A_AXIS
                      = st.counter.a
                    #endif
                    #ifdef B_AXIS
                      = st.counter.b
                    #endif
                    #ifdef C_AXIS
                      = st.counter.c
                    #endif
                    #ifdef U_AXIS
                      = st.counter.u
                    #endif
                    #ifdef V_AXIS
                      = st.counter.v
                    #endif
                    #ifdef W_AXIS
                      = st.counter.w
                    #endif
                      = st.step_event_count >> 1;

                st.resume_block = NULL;
            }

#if MAX_AMASS_LEVEL > 1
            // Adjust Bresenham axis increment counters according to AMASS level.
            if((st.amass_level = st.exec_segment->amass_level)) {
                uint_fast8_t idx = N_AXIS;
                do {
                    idx--;
                    st.steps.value[idx] = st.exec_block->steps.value[idx] >> st.amass_level;
                } while(idx);
            } else
#endif
                memcpy(st.steps.value, st.exec_block->steps.value, sizeof(steps_t));

            if(st.exec_segment->update_pwm)
                st.exec_segment->update_pwm(st.exec_block->spindle, st.exec_segment->spindle_pwm);
            else if(st.exec_segment->update_rpm)
                st.exec_segment->update_rpm(st.exec_block->spindle, st.exec_segment->spindle_rpm);
        } else {
            // Segment buffer empty. Shutdown.
            st_go_idle();

            // Ensure pwm is set properly upon completion of rate-controlled motion.
            if(st.exec_block && st.exec_block->dynamic_rpm && st.exec_block->spindle->cap.laser) {
                prep.current_spindle_rpm = 0.0f;
                st.exec_block->spindle->update_pwm(st.exec_block->spindle, st.exec_block->spindle->pwm_off_value);
            }

            cycles_per_tick = 0;
            st.resume_block = st.exec_block;
            st.exec_block = NULL;
            system_set_exec_state_flag(EXEC_CYCLE_COMPLETE); // Flag main program for cycle complete

            return; // Nothing to do but exit.
        }
    }

    // Check probing state.
    // Monitors probe pin state and records the system position when detected.
    // NOTE: This function must be extremely efficient as to not bog down the stepper ISR.
    if (sys.probing_state == Probing_Active && hal.probe.get_state().triggered) {
        sys.probing_state = Probing_Off;
        memcpy(sys.probe_position, sys.position, sizeof(sys.position));
#ifdef MINIMIZE_PROBE_OVERSHOOT
        bit_true(sys.rt_exec_state, EXEC_MOTION_CANCEL_FAST);
#else
        bit_true(sys.rt_exec_state, EXEC_MOTION_CANCEL);
#endif
    }

    register axes_signals_t step_out = (axes_signals_t){0};

    // Execute step displacement profile by Bresenham line algorithm

    st.counter.x += st.steps.x;
    if(st.counter.x > st.step_event_count) {
        step_out.x = On;
        st.counter.x -= st.step_event_count;
#if ENABLE_BACKLASH_COMPENSATION
        if(!backlash_motion)
#endif
            sys.position[X_AXIS] = sys.position[X_AXIS] + (st.dir_out.x ? -1 : 1);
    }

    st.counter.y += st.steps.y;
    if(st.counter.y > st.step_event_count) {
        step_out.y = On;
        st.counter.y -= st.step_event_count;
#if ENABLE_BACKLASH_COMPENSATION
        if(!backlash_motion)
#endif
            sys.position[Y_AXIS] = sys.position[Y_AXIS] + (st.dir_out.y ? -1 : 1);
    }

    if(st.steps.value[Z_AXIS]) {
        st.counter.z += st.steps.z;
        if(st.counter.z > st.step_event_count) {
            step_out.z = On;
            st.counter.z -= st.step_event_count;
#if ENABLE_BACKLASH_COMPENSATION
            if(!backlash_motion)
#endif
                sys.position[Z_AXIS] = sys.position[Z_AXIS] + (st.dir_out.z ? -1 : 1);
        }
    }

#ifdef A_AXIS
      st.counter.a += st.steps.a;
      if(st.counter.a > st.step_event_count) {
          step_out.a = On;
          st.counter.a -= st.step_event_count;
  #if ENABLE_BACKLASH_COMPENSATION
        if(!backlash_motion)
  #endif
            sys.position[A_AXIS] = sys.position[A_AXIS] + (st.dir_out.a ? -1 : 1);
      }
#endif

#ifdef B_AXIS
      st.counter.b += st.steps.b;
      if(st.counter.b > st.step_event_count) {
          step_out.b = On;
          st.counter.b -= st.step_event_count;
  #if ENABLE_BACKLASH_COMPENSATION
        if(!backlash_motion)
  #endif
            sys.position[B_AXIS] = sys.position[B_AXIS] + (st.dir_out.b ? -1 : 1);
      }
#endif

#ifdef C_AXIS
      st.counter.c += st.steps.c;
      if(st.counter.c > st.step_event_count) {
          step_out.c = On;
          st.counter.c -= st.step_event_count;
  #if ENABLE_BACKLASH_COMPENSATION
        if(!backlash_motion)
  #endif
            sys.position[C_AXIS] = sys.position[C_AXIS] + (st.dir_out.c ? -1 : 1);
      }
#endif

#ifdef U_AXIS
    st.counter.u += st.steps.u;
    if(st.counter.u > st.step_event_count) {
        step_out.u = On;
        st.counter.u -= st.step_event_count;
#if ENABLE_BACKLASH_COMPENSATION
      if(!backlash_motion)
#endif
          sys.position[U_AXIS] = sys.position[U_AXIS] + (st.dir_out.u ? -1 : 1);
    }
  #endif

#ifdef V_AXIS
    st.counter.v += st.steps.v;
    if(st.counter.v > st.step_event_count) {
        step_out.v = On;
        st.counter.v -= st.step_event_count;
  #if ENABLE_BACKLASH_COMPENSATION
      if(!backlash_motion)
  #endif
          sys.position[V_AXIS] = sys.position[V_AXIS] + (st.dir_out.v ? -1 : 1);
    }
#endif

#ifdef W_AXIS
    st.counter.w += st.steps.w;
    if (st.counter.w > st.step_event_count) {
        step_out.w = On;
        st.counter.w -= st.step_event_count;
  #if ENABLE_BACKLASH_COMPENSATION
      if(!backlash_motion)
  #endif
          sys.position[W_AXIS] = sys.position[W_AXIS] + (st.dir_out.w ? -1 : 1);
    }
#endif

    st.step_out.bits = step_out.bits;

    // During a homing cycle, lock out and prevent desired axes from moving.
    if(sys.flags.is_homing)
        st.step_out.bits &= sys.homing_axis_lock.bits;

    if(st.step_count == 0 || --st.step_count == 0) {
        // Segment is complete. Advance segment tail pointer.
        segment_buffer.tail = segment_buffer.tail->next;
    }
}

//! \endcond

// Reset and clear stepper subsystem variables
FLASHMEM void st_reset (void)
{
    if(hal.probe.configure)
        hal.probe.configure(false, false);

    st_go_idle(); // Initialize stepper driver idle state.

#if SPINDLE_SYNC_ENABLE
    if(hal.stepper.pulse_start == st_spindle_sync_out)
        hal.stepper.pulse_start = spindle_tracker.stepper_pulse_start;
#endif

    // NOTE: buffer indices starts from 1 for simpler driver coding!

    // Set up stepper block ringbuffer as circular linked list and add id
    uint_fast8_t idx, idx_max = (sizeof(st_block_buffer) / sizeof(st_block_t)) - 1;
    for(idx = 0 ; idx <= idx_max ; idx++) {
        st_block_buffer[idx].next = &st_block_buffer[idx == idx_max ? 0 : idx + 1];
        st_block_buffer[idx].id = idx + 1;
        st_block_buffer[idx].output_commands = gc_clear_output_commands(st_block_buffer[idx].output_commands);
    }

    // Set up segments ringbuffer as circular linked list, add id and clear AMASS level
    idx_max = (sizeof(segment_buffer) / sizeof(segment_t)) - 1;
    for(idx = 0 ; idx <= idx_max ; idx++) {
        segment_buffer.segments[idx].next = &segment_buffer.segments[idx == idx_max ? 0 : idx + 1];
        segment_buffer.segments[idx].id = idx + 1;
        segment_buffer.segments[idx].amass_level = 0;
    }

    st_prep_block = st_block_buffer;

    // Initialize stepper algorithm variables.
    pl_block = NULL;  // Planner block pointer used by segment buffer
    segment_buffer.tail = segment_buffer.head = segment_buffer.segments; // empty = tail

    memset(&prep, 0, sizeof(prep));
    memset(&st, 0, sizeof(stepper_t));

#if MAX_AMASS_LEVEL > 1
    // amass.level[0]: Normal operation. No AMASS. No upper cutoff frequency. Starts at amass.level[1] cutoff frequency.
    // Defined as step timer frequency / Cutoff frequency in Hz
    amass.level[0] = hal.f_step_timer / 8000;
    for(idx = 1; idx < MAX_AMASS_LEVEL; idx++)
        amass.level[idx] = amass.level[0] << idx;
#endif

    cycles_per_min = (float)hal.f_step_timer * 60.0f;

#ifdef JERK_LOG
    static bool ok = false;

    memset(&jlog, 0, sizeof(jlog_t));

    if(!ok) {
        ok = true;

        static const sys_command_t jerk_command_list[] = {
            {"JLOG", jlog_out, { .noargs = On }, { .str = "output jerk log" } },
        };

        static sys_commands_t jerk_commands = {
            .n_commands = sizeof(jerk_command_list) / sizeof(sys_command_t),
            .commands = jerk_command_list
        };

        system_register_commands(&jerk_commands);
    }
#endif
}

// Called by spindle_set_state() to inform about RPM changes.
// Used by st_prep_buffer() to determine if spindle needs update when dynamic RPM is called for.
void st_rpm_changed (float rpm)
{
    prep.current_spindle_rpm = rpm;
}

// Called by plan_cycle_reinitialize() when blocks already in the planner buffer may have been changed.
void st_plan_changed (void)
{
#if ENABLE_JERK_ACCELERATION
    prep.ahead[0].block = prep.ahead[1].block = NULL; // Collect speed limits anew.
#endif
}

// Called by planner_recalculate() when the executing block is updated by the new plan.
void st_update_plan_block_parameters (bool fast_hold)
{
    // Block being prepped, NULL if at start of a new block. It may already have been flagged for reload.
    plan_block_t *block = pl_block ? pl_block : (prep.recalculate.velocity_profile ? plan_get_current_block() : NULL);

    if(fast_hold) { // NOTE: experimental code!

        hal.irq_disable();

        segment_t *head = (segment_t *)segment_buffer.head;

        if((exec_fast_hold = block && segment_buffer.head->next == segment_buffer.tail)) {
            segment_buffer.head = segment_buffer.tail->next;
            if(st.step_count < 3 || st.step_count < (st.exec_segment->n_step >> 3))
                segment_buffer.head = segment_buffer.head->next;
            while(segment_buffer.head->next != head && segment_buffer.head->ramp_type == Ramp_Decel)
                segment_buffer.head = segment_buffer.head->next;
            // Only drop segments that belong to the block being prepped...
            while(segment_buffer.head->next != head && segment_buffer.head->next->exec_block != st_prep_block)
                segment_buffer.head = segment_buffer.head->next;
            prep.current_speed = segment_buffer.head->current_rate;
            segment_buffer.head = segment_buffer.head->next;
            // ...and hand their steps back to it, or it will end too early and the next block will be entered at speed.
            for(segment_t *segment = (segment_t *)segment_buffer.head; segment != head; segment = segment->next) {
                uint32_t steps = segment->n_step >> segment->amass_level;
                prep.steps_remaining += steps;
                block->millimeters += (float)steps / prep.steps_per_mm;
            }
            prep.current_spindle_rpm = -1.0f; // A pending laser power update may have been dropped, force a new one.
        }

        hal.irq_enable();
    }

    if(pl_block || (fast_hold && exec_fast_hold)) { // Ignore if at start of a new block.
        prep.recalculate.velocity_profile = On;
        block->entry_speed_sqr = prep.current_speed * prep.current_speed; // Update entry speed.
        pl_block = NULL; // Flag st_prep_segment() to load and check active velocity profile.
    }
}

// Changes the run state of the step segment buffer to execute the special parking motion.
FLASHMEM void st_parking_setup_buffer (void)
{
    // Store step execution data of partially completed block, if necessary.
    if (prep.recalculate.hold_partial_block && !prep.recalculate.parking) {
        prep.last_st_block = st_prep_block;
        memcpy(&st_hold_block, st_prep_block, sizeof(st_block_t));
        prep.last_steps_remaining = prep.steps_remaining;
        prep.last_dt_remainder = prep.dt_remainder;
        prep.last_steps_per_mm = prep.steps_per_mm;
    }
    // Set flags to execute a parking motion
    prep.recalculate.parking = On;
    prep.recalculate.velocity_profile = Off;
    pl_block = NULL; // Always reset parking motion to reload new block.
}


// Restores the step segment buffer to the normal run state after a parking motion.
FLASHMEM void st_parking_restore_buffer (void)
{
    // Restore step execution data and flags of partially completed block, if necessary.
    if (prep.recalculate.hold_partial_block) {
        memcpy(prep.last_st_block, &st_hold_block, sizeof(st_block_t));
        st_prep_block = prep.last_st_block;
        prep.steps_remaining = prep.last_steps_remaining;
        prep.dt_remainder = prep.last_dt_remainder;
        prep.steps_per_mm = prep.last_steps_per_mm;
        prep.recalculate.flags = 0;
        prep.recalculate.hold_partial_block = prep.recalculate.velocity_profile = On;
        prep.req_mm_increment = REQ_MM_INCREMENT_SCALAR / prep.steps_per_mm; // Recompute this value.
    } else
        prep.recalculate.flags = 0;

    pl_block = NULL; // Set to reload next block.
}

/* Prepares step segment buffer. Continuously called from main program.

   The segment buffer is an intermediary buffer interface between the execution of steps
   by the stepper algorithm and the velocity profiles generated by the planner. The stepper
   algorithm only executes steps within the segment buffer and is filled by the main program
   when steps are "checked-out" from the first block in the planner buffer. This keeps the
   step execution and planning optimization processes atomic and protected from each other.
   The number of steps "checked-out" from the planner buffer and the number of segments in
   the segment buffer is sized and computed such that no operation in the main program takes
   longer than the time it takes the stepper algorithm to empty it before refilling it.
   Currently, the segment buffer conservatively holds roughly up to 40-50 msec of steps.
   NOTE: Computation units are in steps, millimeters, and minutes.
*/
#if ENABLE_JERK_ACCELERATION

/* Jerk limited velocity profile.
   Speed ramps toward the block nominal speed with acceleration changing at most by jerk, and acceleration is carried
   across block junctions. A junction is a limit to be at or below, not a speed to settle at: braking harder for a
   later, lower limit also meets the earlier ones. Hence only successively lower limits have to be tracked, and only up
   to the distance needed to stop. Before every sub-step it is checked that all of them can still be met, if not braking
   starts at the exact point where it is needed. Braking starts early enough to arrive at the limit speed, stopping short
   of the limit may take less distance but is only a fallback.

   That argument needs the same acceleration and jerk limit all the way, but these depend on the direction of motion.
   They are therefore rounded down to a few levels derived from the axis settings, see jerk_level(). Where a block with
   a lower level follows, its entry is limited to a speed from which the blocks after it can be handled at that level and
   it is entered with zero acceleration. Blocks with a higher level do not need any special handling.
*/

// Largest speed v >= v_other from which a jerk limited speed change (zero acceleration at both ends) reaches v_other
// within distance d. Errs slow.
static float jerk_reach_speed (float v_other, float d, float amax, float jerk)
{
    if(d <= 0.0f)
        return v_other;

    float dv, dv_c = amax * amax / jerk; // Speed change at which max acceleration is just reached.

    if(d <= (2.0f * v_other + dv_c) * amax / jerk) {
        // Max acceleration not reached: d = (2 * v_other + dv) * sqrt(dv / jerk).
        // With x = sqrt(dv): x^3 + p * x = 2 * w, solved in cancellation free form.
        float p = 2.0f * v_other, w = 0.5f * d * sqrtf(jerk);
        float u = cbrtf(w + sqrtf(w * w + p * p * p * (1.0f / 27.0f))), v = p / (3.0f * u);
        float x = 2.0f * w / (u * u + p * (1.0f / 3.0f) + v * v);
        dv = x * x;
    } else {
        // Max acceleration reached: d = (2 * v_other + dv) / 2 * (dv / amax + amax / jerk), a quadratic in dv.
        float b = 2.0f * v_other + dv_c, mc = 2.0f * (d * amax - v_other * dv_c);
        dv = 2.0f * mc / (b + sqrtf(b * b + 4.0f * mc));
    }

    float v = v_other + (dv *= 1.0f - 1e-5f); // Err slow to cover rounding.

    return v - v_other > dv ? nextafterf(v, 0.0f) : v;
}

// Shortest distance to get from speed v with acceleration a (negative when decelerating) down to speed vt with zero
// acceleration, or below it if already decelerating too hard for that. Returns -1.0f if speed will not exceed vt.
static float jerk_brake_distance (float v, float a, float vt, float amax, float jerk)
{
    float t, d = 0.0f;

    if(a > 0.0f) { // Still accelerating, ramp acceleration down to zero first.
        if(v + 0.5f * a * a / jerk - vt <= 1e-5f * vt + 1e-3f)
            return -1.0f;
        t = a / jerk;
        d = t * (v + t * (0.5f * a - jerk * t * (1.0f / 6.0f)));
        v += 0.5f * a * t;
        a = 0.0f;
    } else if(v - vt <= (vt > 0.0f ? 1e-5f * vt + 1e-3f : 0.0f)) // Braking distance is very sensitive to round-off here.
        return -1.0f;

    float a0 = -a, ap;

    if(v - vt <= 0.5f * a0 * a0 / jerk) { // Speed drops below vt while ramping deceleration down.
        t = 2.0f * (v - vt) / (a0 + sqrtf(max(a0 * a0 - 2.0f * jerk * (v - vt), 0.0f)));
        return d + t * (v - t * (0.5f * a0 - jerk * t * (1.0f / 6.0f)));
    } else {
        ap = min(sqrtf(jerk * (v - vt) + 0.5f * a0 * a0), amax);
        t = (ap - a0) / jerk; // Ramp deceleration up to ap,
        d += t * (v - t * (0.5f * a0 + jerk * t * (1.0f / 6.0f)));
        v -= t * (a0 + 0.5f * jerk * t);
        t = max(v - vt - 0.5f * ap * ap / jerk, 0.0f) / ap; // hold it,
        d += t * (v - 0.5f * ap * t);
        v -= ap * t;
    }
    t = ap / jerk; // and ramp it down to zero.

    return d + t * (v - t * (0.5f * ap - jerk * t * (1.0f / 6.0f)));
}

// Acceleration at the end of a jerk limited sub-step toward speed vt, accelerating (dir = 1.0f) or decelerating
// (dir = -1.0f). Shortens *time_var to end at the next kink in the acceleration profile, sets *reached when vt is
// reached with zero acceleration.
static float jerk_ramp (float v, float a, float vt, float dir, float *time_var, bool *reached, float amax, float jerk)
{
    float u = dir * (vt - v), al = dir * a, a_up = min(al + jerk * *time_var, amax), ap, t;

    if((*reached = u <= 0.0f)) {
        *time_var = 0.0f;
        return 0.0f;
    }

    if(a_up <= 0.0f || u - 0.5f * (al + a_up) * *time_var - 0.5f * a_up * a_up / jerk >= 0.0f) {
        if(al < amax * 0.99999f && a_up == amax) // Ramp up or hold, end sub-step where max acceleration is reached.
            *time_var = (amax - al) / jerk;
        return dir * a_up;
    }

    if((ap = min(sqrtf(jerk * u + 0.5f * al * al), amax)) > al * 1.0001f) { // Ramp up to peak that lands on vt,
        if((t = (ap - al) / jerk) >= *time_var)
            return dir * a_up;
        *time_var = t;
        return dir * ap;
    }

    if(ap >= amax * 0.9999f && (t = (u - 0.5f * amax * amax / jerk) / amax) > JERK_MIN_STEP) { // hold max acceleration,
        if(t < *time_var)
            *time_var = t;
        return dir * amax;
    }

    if((t = 2.0f * u / al) > *time_var) // or ramp down linearly to land exactly on vt.
        return dir * al * (1.0f - *time_var / t);

    *time_var = t;
    *reached = true;

    return 0.0f;
}

// Rounds an acceleration (or jerk) limit down to the nearest axis setting divided by a power of two, so that the many
// slightly different limits of e.g. an arc end up as one.
static float jerk_level (plan_block_t *block, bool jerk)
{
    uint_fast8_t idx = N_AXIS;
    float limit = jerk ? block->jerk : block->max_acceleration;
    float level = 0.0f, value;

    do {
        idx--;
        if((value = jerk ? settings.axis[idx].jerk : settings.axis[idx].acceleration) > 0.0f) {
#if ENABLE_ACCELERATION_PROFILES
            value *= block->acceleration_factor;
#endif
            while(value > limit * 1.0001f)
                value *= 0.5f;
            level = max(level, value);
        }
    } while(idx);

    return level > 0.0f ? min(level, limit) : limit;
}

// Distance covered while ramping acceleration a to zero.
static float jerk_settle_distance (float v, float a, float jerk)
{
    float t = fabsf(a) / jerk;

    return t * (v + a * t * (1.0f / 3.0f));
}

// How a limit has to be met.
typedef enum {
    JerkMeet_Speed = 0, // Be at or below the limit speed, stopping before the limit is allowed.
    JerkMeet_Settle,    // As above, and with zero acceleration if the limit requires it.
    JerkMeet_Land,      // Arrive at the limit speed. Needs up to 9% more distance than stopping but does not lose the speed.
} jerk_meet_t;

// Returns true if a limit at distance d can be met from speed v and acceleration a.
static bool jerk_can_meet (float v, float a, float d, jerk_limit_t *limit, jerk_meet_t how)
{
    bool speed_ok = jerk_brake_distance(v, a, limit->speed, prep.amax, prep.jmax) <= d,
         settle_ok = how == JerkMeet_Speed || !limit->settle || (a <= 0.0f && v - 0.5f * a * a / prep.jmax > limit->speed) ||
                      jerk_settle_distance(v, a, prep.jmax) <= d;

    return (speed_ok && settle_ok) || (how != JerkMeet_Land && jerk_brake_distance(v, a, 0.0f, prep.amax, prep.jmax) <= d);
}

// Returns true if all limits can be met from speed v and acceleration a with mm_left remaining in the block.
static bool jerk_check_limits (float v, float a, float mm_left, jerk_limit_t *limit, uint_fast8_t n_limits, jerk_meet_t how)
{
    while(n_limits--) {
        if(!jerk_can_meet(v, a, mm_left - limit[n_limits].mm, &limit[n_limits], how))
            return false;
    }

    return true;
}

// Acceleration at the end of a sub-step toward speed vt. When it is too late to land on vt the acceleration is ramped
// to zero first. If brake is set speed is never increased toward vt.
static float jerk_step (float v, float a, float vt, bool brake, float *time_var, bool *reached)
{
    float vs = v + 0.5f * a * fabsf(a) / prep.jmax, eps = vt * 1e-5f + 0.01f; // Speed when acceleration is ramped to zero.

    *reached = false;

    if(a != 0.0f && ((a > 0.0f && (brake || vs > vt + eps)) || (a < 0.0f && vs < vt - eps && (brake || v > vt)))) {
        float t = fabsf(a) / prep.jmax;
        if(t <= *time_var) {
            *time_var = max(t, JERK_MIN_STEP);
            return 0.0f;
        }
        return a > 0.0f ? a - prep.jmax * *time_var : a + prep.jmax * *time_var;
    }

    if(brake && v <= vt) { // Hold speed.
        *reached = true;
        *time_var = 0.0f;
        return 0.0f;
    }

    return jerk_ramp(v, a, vt, v < vt ? 1.0f : -1.0f, time_var, reached, prep.amax, prep.jmax);
}

// Distance beyond which no limit can matter when moving at up to speed v. Slowing down may take up to 9% longer than
// stopping, and acceleration may have to be ramped to zero first.
static inline float jerk_horizon (float v, float amax, float jerk)
{
    return 1.09f * jerk_brake_distance(v, 0.0f, 0.0f, amax, jerk) + v * amax / jerk;
}

static inline float jerk_entry_speed (plan_block_t *block)
{
    return sqrtf(block->condition.jerk ? block->max_entry_speed_sqr : block->entry_speed_sqr);
}

// Returns true if a block starts a new group: it has lower axis limits than the blocks before it or a trapezoidal profile.
static inline bool jerk_starts_group (plan_block_t *block, float amax, float jerk)
{
    return !block->condition.jerk || block->max_acceleration < amax * 0.9999f || block->jerk < jerk * 0.9999f;
}

// Speed a block that starts a new group can be entered at. Divides the blocks from there on into groups, a new group
// starts when acceleration or jerk has to be lowered, then works back through them.
// Sets *open when blocks added later may change the result.
static float jerk_group_entry_speed (plan_block_t *block, plan_block_t *last, float amax, float jerk, bool *open)
{
    struct {
        plan_block_t *block;
        float amax, jerk;
    } group[JERK_MAX_GROUPS];

    uint_fast8_t n_groups = 0;
    float d = 0.0f, horizon = 0.0f, v, lim, end_speed = -1.0f;
    plan_block_t *end = NULL; // Block following the last group.

    *open = false;

    while(true) {
        if(!block->condition.jerk) { // Trapezoidal blocks are entered at their planned entry speed.
            *open = true;
            end = block;
            end_speed = jerk_entry_speed(block);
            break;
        }
        if(n_groups == 0 || jerk_starts_group(block, amax, jerk)) {
            if(n_groups == JERK_MAX_GROUPS - 1) {
                end = block;
                end_speed = 0.0f;
                break;
            }
            group[n_groups].block = block;
            group[n_groups].amax = amax = min(amax, jerk_level(block, false));
            group[n_groups++].jerk = jerk = min(jerk, jerk_level(block, true));
            d = 0.0f;
            horizon = jerk_horizon(jerk_entry_speed(block), amax, jerk);
        }
        d += block->millimeters;
        if(block == last) {
            *open = true;
            end_speed = 0.0f;
            break;
        }
        if(d > horizon) // Nothing from here on can matter.
            break;
        block = block->next;
    }

    while(n_groups--) {
        amax = group[n_groups].amax;
        jerk = group[n_groups].jerk;
        block = group[n_groups].block;
        v = jerk_entry_speed(block);
        horizon = jerk_horizon(v, amax, jerk);
        d = 0.0f;
        do {
            d += block->millimeters;
            block = block == last ? NULL : block->next;
            lim = block == end || block == NULL ? end_speed : jerk_entry_speed(block);
            if(lim >= 0.0f && lim < v)
                v = min(v, jerk_reach_speed(lim, d, amax, jerk));
        } while(block && block != end && d <= horizon);
        end = group[n_groups].block;
        end_speed = v;
    }

    return end_speed;
}

// Starts a new list at the current block.
static void jerk_ahead_start (jerk_ahead_t *ahead, plan_block_t *last, float speed)
{
    ahead->block = ahead->scanned = pl_block;
    ahead->block_num = prep.block_num;
    ahead->last = last;
    ahead->amax = prep.amax;
    ahead->jerk = prep.jmax;
    ahead->speed = speed;
    ahead->mm = 0.0f;
    ahead->end = JerkEnd_None;
    ahead->n = ahead->reused = 0;
}

// Scans the blocks not yet looked at, up to the horizon, and adds the limits found to the list.
static void jerk_ahead_scan (jerk_ahead_t *ahead, float horizon)
{
    float lim, v = ahead->n ? ahead->limit[ahead->n - 1].speed : ahead->speed;

    while(ahead->end == JerkEnd_None && v > 0.0f && ahead->mm <= horizon) {

        plan_block_t *block = ahead->scanned->next;

        if(ahead->scanned == ahead->last) {
            ahead->end = JerkEnd_Buffer;
            ahead->end_speed = 0.0f;
        } else if(jerk_starts_group(block, ahead->amax, ahead->jerk)) {
            ahead->end = JerkEnd_Group;
            ahead->end_speed = jerk_group_entry_speed(block, ahead->last, ahead->amax, ahead->jerk, &ahead->open);
        } else {
            if((lim = jerk_entry_speed(block)) < v) {
                if(ahead->n == JERK_MAX_LIMITS - 1) { // No room for more, plan for a stop here.
                    ahead->end = JerkEnd_Full;
                    ahead->end_speed = 0.0f;
                    break;
                }
                ahead->limit[ahead->n].block = block;
                ahead->limit[ahead->n].mm = ahead->mm;
                ahead->limit[ahead->n++].speed = v = lim;
            }
            ahead->scanned = block;
            ahead->mm += block->millimeters;
        }
    }
}

// Carries the list over to the next block. Limits hidden by one that has now been passed have to be added.
// Returns false if that is not possible.
static bool jerk_ahead_advance (jerk_ahead_t *ahead)
{
    if(ahead->block->next != pl_block || ahead->scanned == ahead->block || ahead->end == JerkEnd_Full || ++ahead->reused > JERK_MAX_REUSE)
        return false;

    uint_fast8_t i, n = 0, passed = ahead->n && ahead->limit[0].block == pl_block;

    ahead->mm -= pl_block->millimeters;
    for(i = 0; i < ahead->n; i++)
        ahead->limit[i].mm -= pl_block->millimeters;

    if(passed) {

        jerk_ahead_limit_t found[JERK_MAX_LIMITS - 1];
        plan_block_t *block = pl_block, *next_limit = ahead->n > 1 ? ahead->limit[1].block : NULL;
        float lim, d = 0.0f, v = ahead->speed;

        while(block != ahead->scanned && (block = block->next) != next_limit) {
            if((lim = jerk_entry_speed(block)) < v) {
                if(n + ahead->n - 1 == JERK_MAX_LIMITS - 1)
                    return false;
                found[n].block = block;
                found[n].mm = d;
                found[n++].speed = v = lim;
                if(lim <= ahead->limit[0].speed) // None of the hidden limits are lower than the one passed.
                    break;
            }
            d += block->millimeters;
        }

        memmove(&ahead->limit[n], &ahead->limit[1], (ahead->n - 1) * sizeof(jerk_ahead_limit_t));
        memcpy(ahead->limit, found, n * sizeof(jerk_ahead_limit_t));
        ahead->n += n - 1;
    }

    ahead->block = pl_block;
    ahead->block_num = prep.block_num;

    return true;
}

// Collects the speed limits ahead: successively lower junction limits, the end of the buffer (zero speed), the entry to
// blocks with lower axis limits or a trapezoidal profile and the feed hold stop point.
// The limits only change when blocks are added or replanned, so the list is kept and just the blocks that have not been
// looked at before are scanned.
static uint_fast8_t jerk_collect_limits (jerk_ahead_t *ahead, jerk_limit_t *limit, float amax, float jerk)
{
    uint_fast8_t n = 0, i;
    float v, horizon;
    plan_block_t *last = sys.step_control.execute_sys_motion ? pl_block : plan_get_recent_block();

    prep.maximum_speed = prep.target_feed = plan_compute_profile_nominal_speed(pl_block);
    prep.amax = amax;
    prep.jmax = jerk;

    v = prep.maximum_speed * 0.999999f;
    horizon = pl_block->millimeters + jerk_horizon(max(prep.maximum_speed, prep.current_speed), amax, jerk);

    if(!(ahead->block && !sys.step_control.execute_sys_motion && ahead->amax == amax && ahead->jerk == jerk && v <= ahead->speed &&
          (ahead->block_num == prep.block_num || (ahead->block_num + 1 == prep.block_num && jerk_ahead_advance(ahead)))))
        jerk_ahead_start(ahead, last, v);
    else if(ahead->last != last) { // Blocks added.
        ahead->last = last;
        if(ahead->end == JerkEnd_Buffer || (ahead->end == JerkEnd_Group && ahead->open))
            ahead->end = JerkEnd_None;
    }

    jerk_ahead_scan(ahead, horizon);

    if(ahead->end == JerkEnd_Full && v < ahead->speed) { // Make room by leaving out limits that no longer matter.
        jerk_ahead_start(ahead, last, v);
        jerk_ahead_scan(ahead, horizon);
    }

    if(sys.step_control.execute_sys_motion)
        ahead->block = NULL;

    for(i = 0; i < ahead->n && ahead->limit[i].mm <= horizon; i++) {
        if(ahead->limit[i].speed < v) {
            limit[n].mm = -ahead->limit[i].mm;
            limit[n].speed = ahead->limit[i].speed;
            limit[n++].settle = false;
        }
    }

    if(ahead->end != JerkEnd_None && ahead->mm <= horizon) {
        limit[n].mm = -ahead->mm;
        limit[n].speed = ahead->end_speed;
        limit[n++].settle = ahead->end == JerkEnd_Group;
    }

    if(prep.hold) {
        if(n && limit[n - 1].settle && prep.hold_mm < limit[n - 1].mm)
            // Stop point is in a block with lower limits, get there first. It is recalculated when that block is loaded.
            prep.maximum_speed = min(prep.maximum_speed, limit[n - 1].speed);
        else {
            limit[n].mm = prep.hold_mm;
            limit[n].settle = false;
            limit[n++].speed = 0.0f;
        }
    }

    return n;
}

static uint_fast8_t jerk_get_limits (jerk_limit_t *limit)
{
    float amax = jerk_level(pl_block, false), jerk = jerk_level(pl_block, true),
          amax_prev = prep.amax, jerk_prev = prep.jmax;
    uint_fast8_t n = jerk_collect_limits(&prep.ahead[0], limit, amax, jerk);

    // Going to a higher level is optional. Stay at the previous one while braking that was planned with it and that
    // passes through this block to a block with lower limits is in progress.
    if((amax > amax_prev || jerk > jerk_prev) && amax_prev > 0.0f && jerk_prev > 0.0f &&
        !jerk_check_limits(prep.current_speed, prep.accel, pl_block->millimeters + 3.0f * JERK_MM_TOLERANCE, limit, n, JerkMeet_Land))
        n = jerk_collect_limits(&prep.ahead[1], limit, min(amax, amax_prev), min(jerk, jerk_prev));

    // Release braking if its limit is gone, e.g. new blocks were added after the last one.
    uint_fast8_t i = n;
    bool braking = false;
    while(prep.braking && i--)
        braking |= fabsf(limit[i].mm - prep.brake_limit.mm) < 1e-4f && fabsf(limit[i].speed - prep.brake_limit.speed) < 1e-3f;
    prep.braking = braking;

    return n;
}

static inline float jerk_step_distance (float v, float a, float a1, float t)
{
    return t * (v + t * (2.0f * a + a1) * (1.0f / 6.0f));
}

// Computes one sub-step of the jerk limited profile, updates speed, acceleration and *mm_remaining.
// Returns the sub-step time (<= time_var).
static float jerk_sub_step (float time_var, float *mm_remaining, jerk_limit_t *limit, uint_fast8_t n_limits)
{
    bool reached = false, latch = false;
    float v = prep.current_speed, a = prep.accel, a1, t = time_var, d, vt = prep.maximum_speed;

    if(prep.hold && *mm_remaining - prep.hold_mm < 1e-4f && v < 60.0f) { // Feed hold stop point reached.
        if(a < 0.0f && v > 0.0f) {
            // Ramp what is left of the deceleration down to zero, it takes several ms to cover the last 1e-4 mm.
            t = 2.0f * v / -a;
            if(t > time_var) {
                a1 = a * (1.0f - time_var / t);
                d = min(jerk_step_distance(v, a, a1, time_var), 0.5f * max(*mm_remaining - prep.hold_mm, 0.0f));
                *mm_remaining -= d;
                prep.current_speed = max(v + 0.5f * (a + a1) * time_var, 0.0f);
                prep.accel = a1;
                prep.ramp_type = Ramp_Decel;
                return time_var;
            }
        } else
            t = 0.0f;
        prep.mm_complete = *mm_remaining;
        prep.current_speed = prep.accel = 0.0f;
        return t;
    }

    if(prep.braking && *mm_remaining - prep.brake_limit.mm < 1e-4f)
        prep.braking = false; // Limit passed.

    if(!prep.braking) { // Ramp toward the nominal speed, decelerate if above it (feed override reduction).
        a1 = v == vt && a == 0.0f ? 0.0f : jerk_step(v, a, vt, false, &t, &reached);
        d = jerk_step_distance(v, a, a1, t);
        if(!jerk_check_limits(reached ? vt : v + 0.5f * (a + a1) * t, reached ? 0.0f : a1, *mm_remaining - d + JERK_MM_TOLERANCE, limit, n_limits, JerkMeet_Land)) {
            // A limit becomes unreachable: find where braking has to start (bisection on sub-step time).
            float lo = 0.0f, hi = t, mid, am;
            uint_fast8_t i = 16;
            do {
                mid = 0.5f * (lo + hi);
                am = a + (a1 - a) * mid / t;
                if(jerk_check_limits(v + 0.5f * (a + am) * mid, am, *mm_remaining - jerk_step_distance(v, a, am, mid) + JERK_MM_TOLERANCE, limit, n_limits, JerkMeet_Land))
                    lo = mid;
                else
                    hi = mid;
            } while(--i);
            // The limit that binds at the switch point.
            am = a + (a1 - a) * hi / t;
            d = *mm_remaining - jerk_step_distance(v, a, am, hi) + JERK_MM_TOLERANCE;
            for(i = 0; i < n_limits - 1; i++) {
                if(!jerk_can_meet(v + 0.5f * (a + am) * hi, am, d - limit[i].mm, &limit[i], JerkMeet_Land))
                    break;
            }
            prep.brake_limit = limit[i];
            if(lo > JERK_MIN_STEP) { // Continue up to the switch point, brake from there.
                a1 = a + (a1 - a) * lo / t;
                t = lo;
                reached = false;
                latch = true;
            } else
                prep.braking = true;
        }
    }

    if(prep.braking) {

        jerk_meet_t how = JerkMeet_Settle;
        float left = *mm_remaining - prep.brake_limit.mm, creep = min(0.5f * prep.jmax * DT_SEGMENT * DT_SEGMENT, 60.0f);

        if(a == 0.0f && v <= 0.1f * creep) { // Practically stopped.
            if(prep.hold && prep.brake_limit.mm == prep.hold_mm) { // Feed hold, no need to go any further.
                prep.hold_mm = prep.mm_complete = *mm_remaining;
                prep.braking = false;
                prep.current_speed = 0.0f;
                return 0.0f;
            }
            if(prep.brake_limit.speed <= creep && left <= creep * DT_SEGMENT) { // Limit is a stop, cover what remains.
                t = min(time_var, left / creep);
                d = min(t * creep, *mm_remaining - prep.mm_complete);
                if((*mm_remaining -= d) - prep.brake_limit.mm < JERK_MM_TOLERANCE) {
                    *mm_remaining = max(prep.brake_limit.mm, prep.mm_complete);
                    prep.braking = false;
                    prep.current_speed = min(v, prep.brake_limit.speed);
                }
                prep.ramp_type = Ramp_Decel;
                return t;
            }
            latch = true; // Stopped early, release braking for the next sub-step.
        } else if(a == 0.0f && v < 0.9f * prep.brake_limit.speed)
            latch = true; // Slowed down more than needed, as above.

        // Brake no harder than needed: aim for the limit that binds, then for successively lower ones and finally for a
        // stop until all limits can still be met after the sub-step.
        vt = prep.brake_limit.speed;
        while(true) {
            t = time_var;
            a1 = jerk_step(v, a, vt, true, &t, &reached);
            if(t == 0.0f) { // Hold speed up to the limit.
                vt = min(v, vt);
                t = vt > 0.0f ? min(time_var, left / vt) : time_var;
            }
            d = jerk_step_distance(v, a, a1, t);
            if(jerk_check_limits(reached ? vt : v + 0.5f * (a + a1) * t, reached ? 0.0f : a1,
                                  *mm_remaining - d + 3.0f * JERK_MM_TOLERANCE, limit, n_limits, how))
                break;
            if(vt == 0.0f) {
                if(how == JerkMeet_Speed)
                    break;
                how = JerkMeet_Speed; // Speed limits come first, retry without requiring zero acceleration.
                vt = prep.brake_limit.speed;
                continue;
            }
            float lower = 0.0f;
            uint_fast8_t i = n_limits;
            while(i--) {
                if(limit[i].speed < vt && limit[i].speed > lower)
                    lower = limit[i].speed;
            }
            vt = lower;
        }

        if(latch)
            prep.braking = latch = false;
    }

    if((d = v + 0.5f * (a + a1) * t) < 0.0f && !reached) { // Do not reverse if stopping can not be avoided.
        t = max(t * v / (v - d), JERK_MIN_STEP);
        a1 = vt = 0.0f;
        reached = true;
        latch = false;
    }

    // Clip at the end of the block: solve v * t + a * t^2 / 2 + jr * t^3 / 6 = dm for t. Distance increases
    // with t, Newton steps are kept inside the bracket [lo, hi] and replaced by bisection if they leave it.
    if((d = jerk_step_distance(v, a, a1, t)) > *mm_remaining - prep.mm_complete) {
        float jr = (a1 - a) / t, dm = *mm_remaining - prep.mm_complete, lo = 0.0f, hi = t, f, df;
        uint_fast8_t i = 10;
        t *= 0.5f;
        do {
            if((f = t * (v + t * (0.5f * a + jr * t * (1.0f / 6.0f))) - dm) > 0.0f)
                hi = t;
            else
                lo = t;
            df = v + t * (a + 0.5f * jr * t);
            if(!(df > 0.0f && (t -= f / df) >= lo && t <= hi))
                t = 0.5f * (lo + hi);
        } while(--i);
        a1 = a + jr * t;
        d = dm;
        reached = latch = false;
    }

    prep.braking |= latch;
    prep.current_speed = reached ? vt : max(v + 0.5f * (a + a1) * t, 0.0f);
    prep.accel = reached ? 0.0f : a1;
    prep.ramp_type = prep.accel > 0.0f ? Ramp_Accel : (prep.accel < 0.0f ? Ramp_Decel : Ramp_Cruise);
    if((*mm_remaining -= d) - prep.mm_complete < JERK_MM_TOLERANCE * 0.01f) // Avoid being left with a round-off residue.
        *mm_remaining = prep.mm_complete;

    return t;
}

#endif // ENABLE_JERK_ACCELERATION

void st_prep_buffer (void)
{
    // Block step prep buffer, while in a suspend state and there is no suspend motion to execute.
    if (sys.step_control.end_motion)
        return;

    while (segment_buffer.head->next != segment_buffer.tail) { // Check if we need to fill the buffer.

        // Determine if we need to load a new planner block or if the block needs to be recomputed.
        if (pl_block == NULL) {

            // Query planner for a queued block

            pl_block = sys.step_control.execute_sys_motion ? plan_get_system_motion_block() : plan_get_current_block();

            if (pl_block == NULL)
                return; // No planner blocks. Exit.

            if(pl_block->condition.units_per_rev)
                task_add_delayed(plan_sync_velocity, pl_block, 10);

            // Check if we need to only recompute the velocity profile or load a new block.
            if (prep.recalculate.velocity_profile) {
                if(settings.parking.flags.enabled) {
                    if (prep.recalculate.parking)
                        prep.recalculate.velocity_profile = Off;
                    else
                        prep.recalculate.flags = 0;
                } else
                    prep.recalculate.flags = 0;
            } else {

                // Prepare and copy Bresenham algorithm segment data from the new planner block, so that
                // when the segment buffer completes the planner block, it may be discarded when the
                // segment buffer finishes the prepped block, but the stepper ISR is still executing it.

                st_prep_block = st_prep_block->next;

#ifdef JERK_LOG
                memset(&jlog, 0, sizeof(jlog_t));

                jlog.accel = pl_block->acceleration;
                jlog.max_accel = pl_block->max_acceleration;
                jlog.jerk = pl_block->jerk;
#endif

                uint_fast8_t idx = N_AXIS;

                // With AMASS simply bit-shift multiply all Bresenham data by the max AMASS
                // level, such that we never divide beyond the original data anywhere in the algorithm.
                // If the original data is divided, we can lose a step from integer roundoff.
                do {
                    idx--;
                    st_prep_block->steps.value[idx] = pl_block->steps.value[idx] << MAX_AMASS_LEVEL;
                } while(idx);
                st_prep_block->step_event_count = pl_block->step_event_count << MAX_AMASS_LEVEL;
                st_prep_block->direction = pl_block->direction;
                st_prep_block->programmed_rate = pl_block->programmed_rate;
//                st_prep_block->r = pl_block->programmed_rate;
                st_prep_block->millimeters = pl_block->millimeters;
                st_prep_block->steps_per_mm = (float)pl_block->step_event_count / pl_block->millimeters;
                st_prep_block->spindle = pl_block->spindle.hal;
                st_prep_block->output_commands = pl_block->output_commands;
                st_prep_block->overrides = pl_block->overrides;
                st_prep_block->offset_id = pl_block->offset_id;
                st_prep_block->backlash_motion = pl_block->condition.backlash_motion;
                st_prep_block->message = pl_block->message;
#if PLANNER_ADD_MOTION_MODE
                st_prep_block->motion_mode = pl_block->motion_mode;
#endif
                pl_block->message = NULL;
                pl_block->output_commands = NULL;

                // Initialize segment buffer data for generating the segments.
                prep.steps_per_mm = st_prep_block->steps_per_mm;
                prep.steps_remaining = pl_block->step_event_count;
                prep.req_mm_increment = REQ_MM_INCREMENT_SCALAR / prep.steps_per_mm;
                prep.dt_remainder = prep.target_position = 0.0f; // Reset for new segment block
#ifdef KINEMATICS_API
                prep.rate_multiplier = pl_block->rate_multiplier;
#endif

#if ENABLE_JERK_ACCELERATION
                bool was_jerk = prep.jerk;
                prep.block_num++;
                if((prep.jerk = pl_block->condition.jerk)) {
                    // Speed and acceleration carry over, stop points are measured from the end of the new block.
                    prep.hold_mm += pl_block->millimeters;
                    prep.brake_limit.mm += pl_block->millimeters;
                    if(prep.hold && (jerk_level(pl_block, false) < prep.amax || jerk_level(pl_block, true) < prep.jmax))
                        prep.hold = false; // Lower axis limits, recalculate the stop point.
                } else {
                    prep.accel = 0.0f;
                    if(was_jerk)
                        prep.exit_speed = prep.current_speed; // Used as entry speed when in feed hold.
                    if(pl_block->entry_speed_sqr > prep.current_speed * prep.current_speed) // Entered from a jerk limited block slower than planned.
                        pl_block->entry_speed_sqr = prep.current_speed * prep.current_speed;
                }
                if(!prep.jerk) {
#endif
                if (sys.step_control.execute_hold || prep.recalculate.decel_override) {
                    // New block loaded mid-hold. Override planner block entry speed to enforce deceleration.
                    prep.current_speed = prep.exit_speed;
                    pl_block->entry_speed_sqr = prep.exit_speed * prep.exit_speed;
                    prep.recalculate.decel_override = Off;
                } else
                    prep.current_speed = sqrtf(pl_block->entry_speed_sqr);
#if ENABLE_JERK_ACCELERATION
                }
#endif

                // Setup laser mode variables. RPM rate adjusted motions will always complete a motion with the
                // spindle off.
                if ((st_prep_block->dynamic_rpm = pl_block->condition.is_rpm_rate_adjusted)) {
                    // Pre-compute inverse programmed rate to speed up RPM updating per step segment.
                    prep.inv_feedrate = pl_block->condition.is_laser_ppi_mode ? 1.0f : 1.0f / pl_block->programmed_rate;
                } else
                    st_prep_block->dynamic_rpm = !!pl_block->spindle.css;
            }

            /* ---------------------------------------------------------------------------------
             Compute the velocity profile of a new planner block based on its entry and exit
             speeds, or recompute the profile of a partially-completed planner block if the
             planner has updated it. For a commanded forced-deceleration, such as from a feed
             hold, override the planner velocities and decelerate to the target exit speed.
            */
            prep.mm_complete = 0.0f; // Default velocity profile complete at 0.0mm from end of block.
            float inv_2_accel = 0.5f / pl_block->acceleration;

#if ENABLE_JERK_ACCELERATION
            if(prep.jerk) { // The jerk limited profile is computed per sub-step from the limits ahead, a feed hold adds a stop point.
                if(!sys.step_control.execute_hold)
                    prep.hold = false;
                else if(!prep.hold) {
                    prep.hold = true;
                    prep.hold_mm = pl_block->millimeters - max(jerk_brake_distance(prep.current_speed, prep.accel, 0.0f,
                                                                                 jerk_level(pl_block, false),
                                                                                 jerk_level(pl_block, true)), 0.0f);
                }
            } else
#endif
            if (sys.step_control.execute_hold) { // [Forced Deceleration to Zero Velocity]
                // Compute velocity profile parameters for a feed hold in-progress. This profile overrides
                // the planner block profile, enforcing a deceleration to zero speed.
                prep.ramp_type = Ramp_Decel;
                // Compute decelerate distance relative to end of block.
                float decel_dist = pl_block->millimeters - inv_2_accel * pl_block->entry_speed_sqr;
                if(decel_dist < -0.0001f) {
                    // Deceleration through entire planner block. End of feed hold is not in this block.
                    prep.exit_speed = sqrtf(pl_block->entry_speed_sqr - 2.0f * pl_block->acceleration * pl_block->millimeters);
                } else {
                    prep.mm_complete = decel_dist < 0.0001f ? 0.0f : decel_dist; // End of feed hold.
                    prep.exit_speed = 0.0f;
                }
            } else { // [Normal Operation]
                // Compute or recompute velocity profile parameters of the prepped planner block.
                prep.ramp_type = Ramp_Accel; // Initialize as acceleration ramp.
                prep.accelerate_until = pl_block->millimeters;

                float exit_speed_sqr;
                if (sys.step_control.execute_sys_motion)
                    prep.exit_speed = exit_speed_sqr = 0.0f; // Enforce stop at end of system motion.
                else {
                    exit_speed_sqr = plan_get_exec_block_exit_speed_sqr();
                    prep.exit_speed = sqrtf(exit_speed_sqr);
                }

                float nominal_speed = plan_compute_profile_nominal_speed(pl_block);
                float nominal_speed_sqr = nominal_speed * nominal_speed;
                float intersect_distance = 0.5f * (pl_block->millimeters + inv_2_accel * (pl_block->entry_speed_sqr - exit_speed_sqr));

                prep.target_feed = nominal_speed;

                if (pl_block->entry_speed_sqr > nominal_speed_sqr) { // Only occurs during override reductions.

                    prep.accelerate_until = pl_block->millimeters - inv_2_accel * (pl_block->entry_speed_sqr - nominal_speed_sqr);

                    if (prep.accelerate_until <= 0.0f) { // Deceleration-only.
                        prep.ramp_type = Ramp_Decel;
                        // prep.decelerate_after = pl_block->millimeters;
                        // prep.maximum_speed = prep.current_speed;

                        // Compute override block exit speed since it doesn't match the planner exit speed.
                        prep.exit_speed = sqrtf(pl_block->entry_speed_sqr - 2.0f * pl_block->acceleration * pl_block->millimeters);
                        prep.recalculate.decel_override = On; // Flag to load next block as deceleration override.

                        // TODO: Determine correct handling of parameters in deceleration-only.
                        // Can be tricky since entry speed will be current speed, as in feed holds.
                        // Also, look into near-zero speed handling issues with this.

                    } else {
                        // Decelerate to cruise or cruise-decelerate types. Guaranteed to intersect updated plan.
                        prep.decelerate_after = inv_2_accel * (nominal_speed_sqr - exit_speed_sqr); // Should always be >= 0.0 due to planner reinit.
                        prep.maximum_speed = nominal_speed;
                        prep.ramp_type = Ramp_DecelOverride;
                    }
                } else if (intersect_distance > 0.0f) {
                    if (intersect_distance < pl_block->millimeters) { // Either trapezoid or triangle types
                        // NOTE: For acceleration-cruise and cruise-only types, following calculation will be 0.0.
                        prep.decelerate_after = inv_2_accel * (nominal_speed_sqr - exit_speed_sqr);
                        if (prep.decelerate_after < intersect_distance) { // Trapezoid type
                            prep.maximum_speed = nominal_speed;
                            if (pl_block->entry_speed_sqr == nominal_speed_sqr) {
                                // Cruise-deceleration or cruise-only type.
                                prep.ramp_type = Ramp_Cruise;
                            } else {
                                // Full-trapezoid or acceleration-cruise types
                                prep.accelerate_until -= inv_2_accel * (nominal_speed_sqr - pl_block->entry_speed_sqr);
                            }
                        } else { // Triangle type
                            prep.accelerate_until = prep.decelerate_after = intersect_distance;
                            prep.maximum_speed = sqrtf(2.0f * pl_block->acceleration * intersect_distance + exit_speed_sqr);
                        }
                    } else { // Deceleration-only type
                        prep.ramp_type = Ramp_Decel;
                        // prep.decelerate_after = pl_block->millimeters;
                        // prep.maximum_speed = prep.current_speed;
                    }
                } else { // Acceleration-only type
                    prep.accelerate_until = 0.0f;
                    // prep.decelerate_after = 0.0f;
                    prep.maximum_speed = prep.exit_speed;
                }
            }

            if(state_get() != STATE_HOMING)
                sys.step_control.update_spindle_rpm |= pl_block->spindle.hal->cap.laser; // Force update whenever updating block in laser mode.

            exec_fast_hold = false;
        }

        // Block adding new segments until deceleration is started.
        if(exec_fast_hold)
            return;

        // Initialize new segment
        segment_t *prep_segment = (segment_t *)segment_buffer.head;

        // Set new segment to point to the current segment data block.
        prep_segment->exec_block = st_prep_block;
        prep_segment->update_rpm = NULL;
        prep_segment->update_pwm = NULL;

        /*------------------------------------------------------------------------------------
            Compute the average velocity of this new segment by determining the total distance
          traveled over the segment time DT_SEGMENT. The following code first attempts to create
          a full segment based on the current ramp conditions. If the segment time is incomplete
          when terminating at a ramp state change, the code will continue to loop through the
          progressing ramp states to fill the remaining segment execution time. However, if
          an incomplete segment terminates at the end of the velocity profile, the segment is
          considered completed despite having a truncated execution time less than DT_SEGMENT.
            The velocity profile is always assumed to progress through the ramp sequence:
          acceleration ramp, cruising state, and deceleration ramp. Each ramp's travel distance
          may range from zero to the length of the block. Velocity profiles can end either at
          the end of planner block (typical) or mid-block at the end of a forced deceleration,
          such as from a feed hold.
        */
        float dt_max = DT_SEGMENT; // Maximum segment time
        float dt = 0.0f; // Initialize segment time
        float time_var = dt_max; // Time worker variable
        float mm_var; // mm - Distance worker variable
        float speed_var; // Speed worker variable
        float mm_remaining = pl_block->millimeters; // New segment distance from end of block.
        float minimum_mm = mm_remaining - prep.req_mm_increment; // Guarantee at least one step.

        if (minimum_mm < 0.0f)
            minimum_mm = 0.0f;

#if ENABLE_JERK_ACCELERATION
        jerk_limit_t limit[JERK_MAX_LIMITS + 1]; // + feed hold stop point
        uint_fast8_t n_limits = prep.jerk ? jerk_get_limits(limit) : 0;
#endif

        do {

#if ENABLE_JERK_ACCELERATION
            if(prep.jerk) {
                time_var = jerk_sub_step(time_var, &mm_remaining, limit, n_limits);
#ifdef JERK_LOG
                jlog.data[jlog.idx].a0 = prep.accel;
#endif
            } else
#endif
            switch (prep.ramp_type) {

                case Ramp_DecelOverride:
                    speed_var = pl_block->acceleration * time_var;
                    if ((prep.current_speed - prep.maximum_speed) <= speed_var) {
                        // Cruise or cruise-deceleration types only for deceleration override.
                        mm_remaining = prep.accelerate_until;
                        time_var = 2.0f * (pl_block->millimeters - mm_remaining) / (prep.current_speed + prep.maximum_speed);
                        prep.ramp_type = Ramp_Cruise;
                        prep.current_speed = prep.maximum_speed;
                    } else {// Mid-deceleration override ramp.
                        mm_remaining -= time_var * (prep.current_speed - 0.5f * speed_var);
                        prep.current_speed -= speed_var;
                    }
                    break;

                case Ramp_Accel:
                    // NOTE: Acceleration ramp only computes during first do-while loop.
                    speed_var = pl_block->acceleration * time_var;

                    mm_remaining -= time_var * (prep.current_speed + 0.5f * speed_var);
                    if (mm_remaining < prep.accelerate_until) { // End of acceleration ramp.
                        // Acceleration-cruise, acceleration-deceleration ramp junction, or end of block.
                        mm_remaining = prep.accelerate_until; // NOTE: 0.0 at EOB
                        time_var = 2.0f * (pl_block->millimeters - mm_remaining) / (prep.current_speed + prep.maximum_speed);
                        prep.ramp_type = mm_remaining == prep.decelerate_after ? Ramp_Decel : Ramp_Cruise;
                        prep.current_speed = prep.maximum_speed;
                    } else // Acceleration only.
                        prep.current_speed += speed_var;
#ifdef JERK_LOG
                    jlog.data[jlog.idx].accel = prep.ramp_type == Ramp_Accel;
                    jlog.data[jlog.idx].v0 = prep.current_speed;
                    jlog.data[jlog.idx].time_var = time_var;
                    jlog.data[jlog.idx].mm_remaining = mm_remaining;
#endif
                    break;

                case Ramp_Cruise:
                    // NOTE: mm_var used to retain the last mm_remaining for incomplete segment time_var calculations.
                    // NOTE: If maximum_speed*time_var value is too low, round-off can cause mm_var to not change. To
                    //   prevent this, simply enforce a minimum speed threshold in the planner.
                    mm_var = mm_remaining - prep.maximum_speed * time_var;
                    if (mm_var < prep.decelerate_after) { // End of cruise.
                        // Cruise-deceleration junction or end of block.
                        time_var = (mm_remaining - prep.decelerate_after) / prep.maximum_speed;
                        mm_remaining = prep.decelerate_after; // NOTE: 0.0 at EOB
                        prep.ramp_type = Ramp_Decel;
#ifdef JERK_LOG
                        if(jlog.d == 0) jlog.d = jlog.idx;
#endif
                    } else // Cruising only.
                        mm_remaining = mm_var;
                    break;

                default: // case Ramp_Decel:
                    // NOTE: mm_var used as a misc worker variable to prevent errors when near zero speed.
                    speed_var = pl_block->acceleration * time_var; // Used as delta speed (mm/min)

                    if (prep.current_speed > speed_var) { // Check if at or below zero speed.
                        // Compute distance from end of segment to end of block.
                        mm_var = mm_remaining - time_var * (prep.current_speed - 0.5f * speed_var); // (mm)
                        if (mm_var > prep.mm_complete) { // Typical case. In deceleration ramp.
                            mm_remaining = mm_var;
                            prep.current_speed -= speed_var;
                            break; // Segment complete. Exit switch-case statement. Continue do-while loop.
                        }
                    }
                    // Otherwise, at end of block or end of forced-deceleration.
                    {
                        time_var = 2.0f * (mm_remaining - prep.mm_complete) / (prep.current_speed + prep.exit_speed);
                        // When the deceleration ends on a segment boundary, float round-off can leave a
                        // residual speed and distance of a few ULPs (e.g. 9.5e-7 mm/min and 1.2e-7 mm),
                        // whose ratio gives a meaningless segment time of seconds per step: a feed hold
                        // then stays in Hold:1 for 15-30 s and the next segments crawl after resume
                        // (dt_remainder). Decelerating to exit_speed at the block acceleration takes at
                        // most (current_speed - exit_speed) / acceleration: bound the time to that.
                        if(prep.current_speed >= prep.exit_speed) {
                            float time_max = (prep.current_speed - prep.exit_speed) / pl_block->acceleration;
                            if(time_var > time_max)
                                time_var = time_max;
                        }
                    }

                    mm_remaining = prep.mm_complete;
                    prep.current_speed = prep.exit_speed;
            }

#ifdef JERK_LOG
            jlog.data[jlog.idx].v = prep.current_speed;
            jlog.data[jlog.idx].accel = prep.ramp_type == Ramp_Accel;
            jlog.data[jlog.idx].time_var = time_var;
            jlog.data[jlog.idx].mm_remaining = mm_remaining;
#endif

            dt += time_var; // Add computed ramp time to total segment time.

            if (dt < dt_max)
                time_var = dt_max - dt;// **Incomplete** At ramp junction.
            else {
                if (mm_remaining > minimum_mm) { // Check for very slow segments with zero steps.
                    // Increase segment time to ensure at least one step in segment. Override and loop
                    // through distance calculations until minimum_mm or mm_complete.
                    dt_max += DT_SEGMENT;
                    time_var = dt_max - dt;
                } else
                    break; // **Complete** Exit loop. Segment execution time maxed.
            }

        } while (mm_remaining > prep.mm_complete); // **Complete** Exit loop. Profile complete.

        /* -----------------------------------------------------------------------------------
           Compute spindle spindle speed for step segment
        */

        if (sys.step_control.update_spindle_rpm || st_prep_block->dynamic_rpm) {

            float rpm;

            if (pl_block->spindle.state.on) {
                if(pl_block->spindle.css) {
                    float npos = (float)(pl_block->step_event_count - prep.steps_remaining) / (float)pl_block->step_event_count;
                    rpm = spindle_set_rpm(pl_block->spindle.hal,
                                           pl_block->spindle.rpm + pl_block->spindle.css->delta_rpm * npos,
                                            pl_block->spindle.hal->param->override_pct);
                } else {
                    // NOTE: Feed and rapid overrides are independent of PWM value and do not alter laser power/rate.
                    // If current_speed is zero, then may need to be rpm_min*(100/MAX_SPINDLE_RPM_OVERRIDE)
                    // but this would be instantaneous only and during a motion. May not matter at all.
                    rpm = spindle_set_rpm(pl_block->spindle.hal,
                                           pl_block->condition.is_rpm_rate_adjusted && !pl_block->condition.is_laser_ppi_mode
                                            ? pl_block->spindle.rpm * prep.current_speed * prep.inv_feedrate
                                            : pl_block->spindle.rpm, pl_block->spindle.hal->param->override_pct);
                }
            } else
                pl_block->spindle.hal->param->rpm = rpm = 0.0f;

            if(rpm != prep.current_spindle_rpm) {
                if(pl_block->spindle.hal->get_pwm != NULL) {
                    prep.current_spindle_rpm = rpm;
                    prep_segment->update_pwm = pl_block->spindle.hal->update_pwm;
                    prep_segment->spindle_pwm = pl_block->spindle.hal->get_pwm(pl_block->spindle.hal, rpm);
                } else {
                    prep_segment->update_rpm = pl_block->spindle.hal->update_rpm;
                    prep.current_spindle_rpm = prep_segment->spindle_rpm = rpm;
                }
                sys.step_control.update_spindle_rpm = Off;
            }
        }

        /* -----------------------------------------------------------------------------------
           Compute segment step rate, steps to execute, and apply necessary rate corrections.
           NOTE: Steps are computed by direct scalar conversion of the millimeter distance
           remaining in the block, rather than incrementally tallying the steps executed per
           segment. This helps in removing floating point round-off issues of several additions.
           However, since floats have only 7.2 significant digits, long moves with extremely
           high step counts can exceed the precision of floats, which can lead to lost steps.
           Fortunately, this scenario is highly unlikely and unrealistic in CNC machines
           supported by grblHAL (i.e. exceeding 10 meters axis travel at 200 step/mm).
        */
        float step_dist_remaining = prep.steps_per_mm * mm_remaining; // Convert mm_remaining to steps
        uint32_t n_steps_remaining = (uint32_t)ceilf(step_dist_remaining); // Round-up current steps remaining

        // Round-off can add a step when a feed hold ends right at the start of a block, the unsigned step count
        // below would then wrap around and the motion never end.
        if(n_steps_remaining > prep.steps_remaining)
            n_steps_remaining = prep.steps_remaining;

        prep_segment->n_step = (uint_fast16_t)(prep.steps_remaining - n_steps_remaining); // Compute number of steps to execute.

        // Bail if we are at the end of a feed hold and don't have a step to execute.
        if (prep_segment->n_step == 0 && sys.step_control.execute_hold) {
            // Less than one step to decelerate to zero speed, but already very close. AMASS
            // requires full steps to execute. So, just bail.
            sys.step_control.end_motion = On;
            if (settings.parking.flags.enabled && !prep.recalculate.parking)
                prep.recalculate.hold_partial_block = On;
            return; // Segment not generated, but current step data still retained.
        }

        // Compute segment step rate. Since steps are integers and mm distances traveled are not,
        // the end of every segment can have a partial step of varying magnitudes that are not
        // executed, because the stepper ISR requires whole steps due to the AMASS algorithm. To
        // compensate, we track the time to execute the previous segment's partial step and simply
        // apply it with the partial step distance to the current segment, so that it minutely
        // adjusts the whole segment rate to keep step output exact. These rate adjustments are
        // typically very small and do not adversely effect performance, but ensures that grblHAL
        // outputs the exact acceleration and velocity profiles as computed by the planner.
        dt += prep.dt_remainder; // Apply previous segment partial step execute time
        float inv_rate = dt / ((float)prep.steps_remaining - step_dist_remaining); // Compute adjusted step rate inverse

        // Compute timer ticks per step for the prepped segment.
        uint32_t cycles = (uint32_t)ceilf(cycles_per_min * inv_rate); // (cycles/step)

        // Record end position of segment relative to block if spindle synchronized motion
        if((prep_segment->spindle_sync = pl_block->spindle.state.synchronized && !pl_block->condition.units_per_rev)) {
            prep.target_position += dt * prep.target_feed;
            prep_segment->cruising = prep.ramp_type == Ramp_Cruise;
            prep_segment->target_position = prep.target_position; //st_prep_block->millimeters - pl_block->millimeters;
        }


#ifdef JERK_LOG
if(jlog.idx < sizeof(jlog.data) - 1 && prep.ramp_type != Ramp_Cruise) {
    jlog.data[jlog.idx].n_step = prep_segment->n_step;
    jlog.data[jlog.idx].acc_step = jlog.idx == 0 ? prep_segment->n_step : jlog.data[jlog.idx-1].acc_step + prep_segment->n_step;
    jlog.data[jlog.idx].time = cycles;
    jlog.idx++;
}
#endif

#if MAX_AMASS_LEVEL > 1
        // Compute step timing and multi-axis smoothing level.
        // NOTE: AMASS overdrives the timer with each level.
        if(cycles > amass.level[0]) {
            uint_fast8_t level = 0;
            while(++level < MAX_AMASS_LEVEL && cycles > amass.level[level]);
            cycles >>= level;
            prep_segment->n_step <<= level;
            prep_segment->amass_level = level;
        } else
            prep_segment->amass_level = 0;
#endif

        prep_segment->cycles_per_tick = cycles;
        prep_segment->current_rate = prep.current_speed;
        prep_segment->ramp_type = prep.ramp_type;

        // Segment complete! Increment segment pointer, so stepper ISR can immediately execute it.
        segment_buffer.head = segment_buffer.head->next;

        // Update the appropriate planner and segment data.
        pl_block->millimeters = mm_remaining;
        prep.steps_remaining = n_steps_remaining;
        prep.dt_remainder = ((float)n_steps_remaining - step_dist_remaining) * inv_rate;

        // Check for exit conditions and flag to load next planner block.
        if (mm_remaining <= prep.mm_complete) {

            if(pl_block->condition.units_per_rev)
                task_delete(plan_sync_velocity, NULL);

            // End of planner block or forced-termination. No more distance to be executed.
            if (mm_remaining > 0.0f) { // At end of forced-termination.
                // Reset prep parameters for resuming and then bail. Allow the stepper ISR to complete
                // the segment queue, where realtime protocol will set new state upon receiving the
                // cycle stop flag from the ISR. Prep_segment is blocked until then.
                sys.step_control.end_motion = On;
                if (settings.parking.flags.enabled && !prep.recalculate.parking)
                    prep.recalculate.hold_partial_block = On;
                return; // Bail!
            } else { // End of planner block
                // The planner block is complete. All steps are set to be executed in the segment buffer.
                if (sys.step_control.execute_sys_motion) {
                    sys.step_control.end_motion = On;
                    return;
                }
                pl_block = NULL; // Set pointer to indicate check and load next planner block.
                plan_discard_current_block();
            }
        }
    }
}


// Called by realtime status reporting to fetch the current speed being executed. This value
// however is not exactly the current speed, but the speed computed in the last step segment
// in the segment buffer. It will always be behind by up to the number of segment blocks (-1)
// divided by the ACCELERATION TICKS PER SECOND in seconds.
float st_get_realtime_rate (void)
{
    return state_get() & (STATE_CYCLE|STATE_HOMING|STATE_HOLD|STATE_JOG|STATE_SAFETY_DOOR)
#ifdef KINEMATICS_API
            ? prep.current_speed * prep.rate_multiplier
#else
            ? prep.current_speed
#endif
            : 0.0f;
}

motion_mode_t st_get_motion_mode (void)
{
#if PLANNER_ADD_MOTION_MODE
    return st.exec_block ? st.exec_block->motion_mode : gc_state.modal.motion;
#else
    return gc_state.modal.motion;
#endif
}

offset_id_t st_get_offset_id (void)
{
    plan_block_t *pl_block;

    return st.exec_block
            ? st.exec_block->offset_id
            : (sys.holding_state == Hold_Complete && (pl_block = plan_get_current_block())
                ? pl_block->offset_id
                : -1);
}

// Called by driver setup function to get initial enable signals state
// TODO: returns all disabled for now, should return enabled according to configuration if
//       not using Trinamic drivers since Trinamic drivers are init'ed after driver setup?
axes_signals_t st_get_enable_out (void)
{
    axes_signals_t enable;

//
//    enable.mask = (settings.steppers.idle_lock_time == 255 ? AXES_BITMASK : settings.steppers.energize.mask) ^ settings.steppers.enable_invert.mask;

    enable.mask = settings.steppers.enable_invert.mask;

    return enable;
}
