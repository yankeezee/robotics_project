"""Optional shared receding-horizon continuation, never changing the legacy mode.

The candidate's first command is executed for one control interval. Future
commands are a wheel-/acceleration-feasible target-tracking continuation, not
an instantaneous jump to cruise speed. Both modes call the same implementation;
only planner._positions_for selects stationary versus estimated-velocity people.
"""
from dataclasses import replace
import math
from .core import Command, advance, brake, wheel_speeds
from .guidance import proximity_speed_limit


def clip(value, low, high):
    return max(low, min(high, value))


def reachable_command(previous, desired_v, desired_w, dt, p, speed_cap):
    """Project jointly into dynamic window and coupled wheel-speed diamond."""
    lo_v = max(0.0, previous.v-p.max_acceleration*dt)
    hi_v = max(lo_v, min(p.max_speed, speed_cap, previous.v+p.max_acceleration*dt))
    lo_w = max(-p.max_turn_rate, previous.omega-p.max_angular_acceleration*dt)
    hi_w = min(p.max_turn_rate, previous.omega+p.max_angular_acceleration*dt)
    linear_wheel_limit = p.wheel_radius*p.max_wheel_speed
    max_abs_w = max(0.0, (linear_wheel_limit-lo_v)*2/p.wheel_separation)
    lo_w, hi_w = max(lo_w, -max_abs_w), min(hi_w, max_abs_w)
    if lo_w > hi_w+1e-10:
        raise ValueError('Previous command is outside the feasible dynamic window')
    w = clip(desired_w, lo_w, hi_w)
    hi_v = min(hi_v, linear_wheel_limit-p.wheel_separation*abs(w)/2)
    return Command(clip(desired_v, lo_v, max(lo_v, hi_v)), w)


def tracking_command(pose, target, previous, dt, p, cap):
    dx, dy = target[0]-pose.x, target[1]-pose.y
    error = math.atan2(math.sin(math.atan2(dy, dx)-pose.yaw),
                       math.cos(math.atan2(dy, dx)-pose.yaw))
    desired_w = clip(getattr(p,'recovery_heading_gain',2.5)*error, -p.max_turn_rate, p.max_turn_rate)
    desired_v = cap*max(0.0, math.cos(error))*min(1.0, math.hypot(dx,dy)/.20)
    if getattr(p,'recovery_drive_during_turn',False):
        desired_v=cap*min(1.0,math.hypot(dx,dy)/.20)
    if getattr(p,'recovery_turn_before_drive',False) and abs(error)>.35:
        desired_v=0.0
    return reachable_command(previous, desired_v, desired_w, dt, p, cap)


def sequence_rollout(planner, obs, first, control_dt, target, cap, braking_only=False, model_buffer=None, primitive_lane=None):
    """Return a checked continuation AND a bounded braking tail, or None."""
    p = planner.p
    control_parameters=p
    if getattr(p,'recovery_goal_shortcut',False) and target==obs.goal:
        control_parameters=replace(p,recovery_turn_before_drive=True,recovery_drive_during_turn=False)
    buffer=p.pedestrian_model_buffer if model_buffer is None else model_buffer
    if not 0 <= buffer <= p.pedestrian_model_buffer:
        raise ValueError('Model buffer must be between zero and the nominal reserve')
    checking=p if buffer==p.pedestrian_model_buffer else replace(p,pedestrian_model_buffer=buffer)
    guard = None
    def step(pose,command,time,duration):
        if p.recovery_near_field_guard:
            from .near_field import interval_clear
            velocities=planner._near_velocities if len(planner._near_velocities)==len(obs.pedestrians) else tuple(None for _ in obs.pedestrians)
            if not interval_clear(obs,pose,command,time,duration,control_dt,velocities,p):
                planner._near_rejections+=1
                return pose,-math.inf
        if guard is not None:
            end=advance(pose,command,duration)
            error=abs(command.v*command.omega)*duration*duration/8
            ok=guard.check(obs,pose,end,planner._positions_for(obs,time),
                           planner._positions_for(obs,time+duration),error,command,duration)
            return end, p.safety_margin if ok else -math.inf
        if checking is p:
            return planner._step(obs,pose,command,time,duration)
        from .planning import segment_clearance
        end=advance(pose,command,duration)
        error=abs(command.v*command.omega)*duration*duration/8
        gap=segment_clearance(pose,end,planner._positions_for(obs,time),
                              planner._positions_for(obs,time+duration),obs,checking,error)
        return end,gap
    # Ordinary tiers preserve 0.20 m physical clearance; the EXTRA model
    # reserve can be soft. Opt-in margin restoration separately handles an
    # existing pedestrian intrusion, with no worsening and a restored endpoint.
    # Static obstacles and walls always retain the full margin.
    if getattr(p,'recovery_dynamic_escape',False):
        # Stopping into an oncoming person's future path is not a safe
        # recovery action. Require an immediate bounded stop for STATIC
        # geometry; people remain checked through the complete maneuver and
        # its terminal stop. The first actual interval is checked below too.
        from .planning import segment_clearance
        stop_pose,stop_time,stop=obs.pose,0.0,first
        stop_dt=control_dt
        while True:
            end=advance(stop_pose,stop,stop_dt)
            error=abs(stop.v*stop.omega)*stop_dt*stop_dt/8
            gap=segment_clearance(stop_pose,end,(),(),obs,checking,error)
            if gap<p.safety_margin:
                return None
            stop_pose=end
            stop_time+=stop_dt
            if abs(stop.v)+abs(stop.omega)<=1e-9:
                break
            stop=brake(stop,stop_dt,p)
            if abs(stop.v)+abs(stop.omega)<=1e-9:
                break
            stop_dt=min(p.rollout_step,max(abs(stop.v)/p.max_acceleration,
                                          abs(stop.omega)/p.max_angular_acceleration))
    elif checking is p:
        if not planner.braking_admissible(obs,first,control_dt):
            return None
    else:
        stop_pose,gap=step(obs.pose,first,0.0,control_dt)
        stop_time,stop=control_dt,first
        if gap < p.safety_margin:
            return None
        while abs(stop.v)+abs(stop.omega)>1e-9:
            stop_dt=min(p.rollout_step,max(abs(stop.v)/p.max_acceleration,abs(stop.omega)/p.max_angular_acceleration))
            stop_pose,gap=step(stop_pose,stop,stop_time,stop_dt)
            if gap < p.safety_margin:
                return None
            stop=brake(stop,stop_dt,p)
            stop_time+=stop_dt
    if getattr(p,'recovery_restore_margin',False) and p.recovery_dynamic_escape and buffer==0:
        from .margin_recovery import MarginRecoveryGuard
        candidate_guard=MarginRecoveryGuard(obs,p)
        if candidate_guard.active:
            guard=candidate_guard
        elif p.recovery_keep_model_reserve and p.pedestrian_model_buffer>0:
            return None  # No current reserve intrusion justifies dropping the reserve.
    pose, current, elapsed = obs.pose, first, 0.0
    minimum = math.inf
    profile = []
    progress_integral = heading_integral = speed_integral = turn_integral = 0.0
    initial = math.dist((pose.x, pose.y), target)
    duration = min(control_dt, p.horizon)
    previous_hold = control_dt
    while elapsed < p.horizon-1e-10:
        if elapsed:
            # Use actual controller intervals rather than assuming the next
            # command has already had a 100 ms interval to accelerate.
            duration = min(control_dt,p.rollout_step,p.horizon-elapsed)
            if primitive_lane is not None:
                from .maneuvers import lane_command
                current=lane_command(pose,primitive_lane,obs.goal,current,previous_hold,p,cap)
            else:
                current=(brake(current,previous_hold,p) if braking_only else
                         tracking_command(pose,target,current,previous_hold,control_parameters,cap))
        profile.append(dict(start_s=elapsed,duration_s=duration,v_m_s=current.v,
                            omega_rad_s=current.omega,phase='continuation'))
        pose, gap = step(pose,current,elapsed,duration)
        if gap < p.safety_margin:
            return None
        minimum = min(minimum,guard.minimum if guard is not None else gap)
        elapsed += duration
        progress_integral += (initial-math.dist((pose.x,pose.y),target))*duration
        heading = math.atan2(target[1]-pose.y,target[0]-pose.x)
        heading_integral += math.cos(heading-pose.yaw)*duration
        speed_integral += current.v*duration
        turn_integral += abs(current.omega)*duration
        previous_hold = duration
    if guard is not None and not guard.restored:
        return None
    end_pose = pose
    # Check the tail from the actually rolled-out terminal command/state.
    tail = current
    while abs(tail.v)+abs(tail.omega) > 1e-9:
        duration = min(p.rollout_step,max(abs(tail.v)/p.max_acceleration,
                                        abs(tail.omega)/p.max_angular_acceleration))
        profile.append(dict(start_s=elapsed,duration_s=duration,v_m_s=tail.v,
                            omega_rad_s=tail.omega,phase='braking_tail'))
        pose,gap = step(pose,tail,elapsed,duration)
        if gap < p.safety_margin:
            return None
        minimum = min(minimum,guard.minimum if guard is not None else gap)
        tail = brake(tail,duration,p)
        elapsed += duration
    remaining = math.dist((end_pose.x,end_pose.y),target)
    # Integrating the shared objective over the sequence prevents continually
    # postponing a useful turn to a future control step that is never executed.
    score = (4*(initial-remaining)+2*progress_integral/p.horizon
             +.4*heading_integral/p.horizon+.08*min(minimum,2.0)
             +.2*speed_integral/p.horizon-.03*turn_integral/p.horizon)
    return score, minimum, profile


def recovery_command(planner, obs, previous, dt):
    from .planning import samples
    p = planner.p
    decision = planner.recovery_guidance.choose(obs)
    if (getattr(p,'recovery_goal_shortcut',False) and not decision.reason.startswith('edge_yield')
            and math.dist((obs.pose.x,obs.pose.y),obs.goal)<=p.pedestrian_detour_distance):
        from .planning import segment_clearance
        from .core import Pose
        endpoint=Pose(*obs.goal,obs.pose.yaw)
        gap=segment_clearance(obs.pose,endpoint,obs.pedestrians,obs.pedestrians,obs,p)
        if gap>=p.safety_margin:
            physical=segment_clearance(obs.pose,endpoint,obs.pedestrians,obs.pedestrians,obs,
                                        replace(p,pedestrian_model_buffer=0))
            decision=replace(decision,target=obs.goal,active=False,escape=True,lane_y=None,
                             corridor_clearance_m=physical,reason='goal_corridor',pedestrian_ids=())
    target = decision.target
    turn_to_target_first=(p.recovery_turn_before_drive or
                         (getattr(p,'recovery_goal_shortcut',False) and target==obs.goal))
    tracking_parameters=(replace(p,recovery_turn_before_drive=True,recovery_drive_during_turn=False)
                         if turn_to_target_first else p)
    radial_cap = proximity_speed_limit(obs,p)
    use_primitive=(getattr(p,'recovery_lane_primitive',False) and decision.active and
                   not decision.reason.startswith('edge_yield') and decision.lane_y is not None)
    if use_primitive:
        from .maneuvers import lane_command
        if getattr(planner,'_lane_commitment',None) is None:
            lane=decision.lane_y
            if getattr(p,'recovery_primitive_nearest_side',False) and obs.pedestrians:
                nearest=min(obs.pedestrians,key=lambda c:math.hypot(c.x-obs.pose.x,c.y-obs.pose.y))
                wall=obs.half_width-p.robot_radius-p.safety_margin-p.route_buffer
                lane=(-wall if nearest.y>=obs.pose.y else wall)
            planner._lane_commitment=lane
        lane=planner._lane_commitment
        direction=1 if obs.goal[0]>=obs.pose.x else -1
        primitive_target=(obs.pose.x+direction*p.passing_lookahead,lane)
        buffers=[p.pedestrian_model_buffer]
        if getattr(p,'recovery_soft_model_buffer',False) and p.pedestrian_model_buffer:
            buffers.append(0.0)
        winner=None
        primitive_caps=([p.max_speed] if getattr(p,'recovery_primitive_cruise_priority',False)
                        else sorted({radial_cap,p.max_speed}))
        for reserve in buffers:
            for primitive_cap in primitive_caps:
                first=lane_command(obs.pose,lane,obs.goal,previous,dt,p,primitive_cap)
                result=sequence_rollout(planner,obs,first,dt,primitive_target,primitive_cap,
                                        model_buffer=reserve,primitive_lane=lane)
                if result is not None and (winner is None or result[0]>winner[0]):
                    winner=(*result,first,primitive_cap,reserve)
            if winner is not None:
                break
        if winner is not None:
            score,gap,profile,command,selected_cap,reserve=winner
            planner.diagnostics=dict(mode='passing',speed_limit_m_s=selected_cap,target=primitive_target,
                feasible_candidates=1,recovery_enabled=True,radial_speed_limit_m_s=radial_cap,
                cap_override=selected_cap>radial_cap+1e-12,guidance_reason=decision.reason,
                lane_y=lane,guidance_corridor_clearance_m=decision.corridor_clearance_m,
                guidance_pedestrian_ids=decision.pedestrian_ids,predicted_min_clearance_m=gap,
                continuation_commands=profile,continuation_policy='lane_primitive',
                strict_feasible_candidates=int(reserve==p.pedestrian_model_buffer),
                nominal_model_buffer_m=p.pedestrian_model_buffer,selected_model_buffer_m=reserve,
                reserve_relaxed=reserve<p.pedestrian_model_buffer,
                margin_recovery_active=bool(p.recovery_restore_margin and gap<p.safety_margin),
                reserve_recovery_active=bool(p.recovery_keep_model_reserve and reserve==0 and gap<p.safety_margin+p.pedestrian_model_buffer),failure_reason=None)
            return command
    else:
        planner._lane_commitment=None
    # A guidance decision merely permits considering a faster escape. It never
    # bypasses trajectory, first-command-stop or terminal-stop rejection.
    clear_committed_route = (decision.active and decision.corridor_clearance_m
                             >= p.safety_margin+p.pedestrian_model_buffer)
    cap = p.max_speed if decision.escape or clear_committed_route else radial_cap
    low_w = max(-p.max_turn_rate,previous.omega-p.max_angular_acceleration*dt)
    high_w = min(p.max_turn_rate,previous.omega+p.max_angular_acceleration*dt)
    ws = samples(low_w,high_w,getattr(p,'recovery_yaw_samples',13))
    if low_w <= 0 <= high_w:
        ws.append(0.0)
    best, best_result, feasible = brake(previous,dt,p),None,0
    candidates = []
    for candidate_cap in sorted({radial_cap,cap}):
        low_v = max(0.0,previous.v-p.max_acceleration*dt)
        high_v = max(low_v,min(p.max_speed,candidate_cap,previous.v+p.max_acceleration*dt))
        heading_error=math.atan2(math.sin(math.atan2(target[1]-obs.pose.y,target[0]-obs.pose.x)-obs.pose.yaw),
                                 math.cos(math.atan2(target[1]-obs.pose.y,target[0]-obs.pose.x)-obs.pose.yaw))
        if turn_to_target_first and abs(heading_error)>.35:
            high_v=low_v
        vs = samples(low_v,high_v,getattr(p,'recovery_velocity_samples',7))
        candidates.extend((Command(v,w),candidate_cap,False) for v in vs for w in ws)
        candidates.append((tracking_command(obs.pose,target,previous,dt,tracking_parameters,candidate_cap),candidate_cap,False))
    # Retain a genuinely braking/holding continuation rather than assuming
    # that every first braking command will accelerate toward the target later.
    candidates.append((brake(previous,dt,p),radial_cap,True))
    if decision.reason=='edge_yield_hold':
        candidates=[(brake(previous,dt,p),radial_cap,True)]
    buffers=[p.pedestrian_model_buffer]
    if getattr(p,'recovery_soft_model_buffer',False) and p.pedestrian_model_buffer>0:
        buffers.append(0.0)
    strict_feasible=0
    selected_buffer=p.pedestrian_model_buffer
    for model_buffer in buffers:
        for cmd,candidate_cap,braking_only in candidates:
            if max(map(abs,wheel_speeds(cmd,p))) > p.max_wheel_speed+1e-9:
                continue
            result=sequence_rollout(planner,obs,cmd,dt,target,candidate_cap,braking_only,model_buffer)
            if result is None:
                continue
            feasible+=1
            if best_result is None or result[0]>best_result[0]:
                best,best_result=cmd,(*result,candidate_cap,braking_only)
                selected_buffer=model_buffer
        if model_buffer==p.pedestrian_model_buffer:
            strict_feasible=feasible
        # Nominal reserve is preferred lexicographically, not traded for speed.
        if best_result is not None:
            break
    selected_cap = radial_cap if best_result is None else best_result[3]
    planner.diagnostics = dict(
        mode='braking' if best_result is None else ('passing' if decision.active else 'tracking'),
        speed_limit_m_s=selected_cap,target=target,feasible_candidates=feasible,
        recovery_enabled=True,radial_speed_limit_m_s=radial_cap,
        cap_override=bool(best_result is not None and selected_cap>radial_cap+1e-12),
        guidance_reason=decision.reason,lane_y=decision.lane_y,
        guidance_corridor_clearance_m=decision.corridor_clearance_m,
        guidance_pedestrian_ids=decision.pedestrian_ids,
        predicted_min_clearance_m=None if best_result is None else best_result[1],
        continuation_commands=[] if best_result is None else best_result[2],
        continuation_policy=None if best_result is None else ('braking' if best_result[4] else 'target_tracking'),
        strict_feasible_candidates=strict_feasible,
        nominal_model_buffer_m=p.pedestrian_model_buffer,selected_model_buffer_m=selected_buffer,
        reserve_relaxed=bool(best_result is not None and selected_buffer<p.pedestrian_model_buffer),
        margin_recovery_active=bool(p.recovery_restore_margin and best_result is not None and best_result[1]<p.safety_margin),
        reserve_recovery_active=bool(p.recovery_keep_model_reserve and best_result is not None and selected_buffer==0 and best_result[1]<p.safety_margin+p.pedestrian_model_buffer),
        failure_reason='no_checked_continuation' if best_result is None else None)
    return best
