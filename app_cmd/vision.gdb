printf "USB: latest length=%u (expected %u), length drops=%u, CRC errors=%u, watchdog left=%u ms\n", vis_comm_media_usb.rx_len, vis_comm_media.rx_frame_len, vis_comm_media.lost_frames, vis_comm_rx_proto.rx_err, vis_comm_media_daemon.temp_count
echo Latest full-length packet (before CRC validation):\n
x/50bx vis_comm_media_rx_buff
printf "Last CRC-valid RX: interval=%llu us id=0x%02x timestamp=%u appear=%u shoot_rate_u8=%u shoot=%g shoot_rate=%g\n", vision_rx_interval_us, vision_rx.cmd_ID, vision_rx.time_stamp, vision_rx.appear, vision_rx.shoot_rate_u8, vision_rx.shoot, vision_rx.shoot_rate
echo Frame sampled by app_cmd:\n
set $snap = 'app_cmd.c'::snapshot
set $decision = 'app_cmd.c'::decision
set $control = 'app_cmd.c'::control
print $snap.vision
printf "SBUS: CH4=%g CH5=%g CH7=%g CH9=%g, gimbal_online=%u\n", remote.ch[4], remote.ch[5], remote.ch[7], remote.ch[9], $snap.gimbal_online
print $decision.mode
print $snap.gimbal.state
print $control.safety_result
print $control.hole.status
print $control.hole.index
print $control.hole_aborted
print $snap.shoot
printf "Vision: online=%u requested=%u active=%u fire_permitted=%u\n", $snap.vision_online, $decision.vision_requested, $decision.vision_active, $decision.vision_fire_permitted
print $decision.shoot
echo Command sampled by app_shoot:\n
print 'app_shoot.c'::command
printf "Motor watchdog left (ms): friction=%u feeder=%u, feeder enabled=%u ready=%u\n", friction_motor_daemon.temp_count, trigger_motor_daemon.temp_count, trigger_ctrl.enable, trigger_gate.ready
print trigger_gate.consumed
print jam.occurrence_count
print trigger.state
if !$decision.vision_requested
  echo [NOT_REQUESTED] Check CH5, gimbal posture and chassis mode.\n
end
if $decision.vision_requested && !$snap.vision_online
  echo [OFFLINE] No fresh vision frame. Check USB length, CRC and timing.\n
end
if $decision.vision_requested && $snap.vision_online && !$decision.vision_active
  echo [INVALID_TARGET] Check sampled cmd_ID, appear and finite target data.\n
end
if vis_comm_media_daemon.reload_count && vision_rx_interval_us >= 1000 * vis_comm_media_daemon.reload_count
  echo [FRAME_GAP] Last valid frame interval reached the watchdog limit.\n
end
if $decision.vision_active && remote.ch[9] < -0.75
  echo [CH9_OFF] CH9 disables both motors.\n
end
if $decision.vision_active && $snap.vision.shoot > 0.5 && $snap.vision.shoot_rate != 1 && $snap.vision.shoot_rate != 2 && $snap.vision.shoot_rate != 3
  echo [INVALID_RATE] Vision shoot_rate must be 1, 2 or 3.\n
end
if trigger_gate.fault_blocked
  echo [FEEDER_FAULT] Check jam or trajectory failure. A valid release is required after a fault.\n
end
if $decision.vision_active && $snap.vision.shoot <= 0.5
  echo [NO_REQUEST] The sampled shoot value is not an active request.\n
end
if $decision.vision_active && !trigger_ctrl.enable && !trigger_gate.fault_blocked
  if !friction_motor_daemon.temp_count || !trigger_motor_daemon.temp_count
    echo [MOTOR_OFFLINE] Motor feedback is not fresh.\n
  else
    echo [NOT_READY] Check CH9, friction mode and command freshness.\n
  end
end
if !'app_shoot.c'::command.visual_control && 'app_shoot.c'::command.fire_mode != FIRE_MODE_OFF_e && trigger_ctrl.enable && trigger.state == TRIGGER_IDLE && trigger_gate.consumed == 'app_shoot.c'::command.request_id
  echo [HELD] Feeder idle; previous request consumed. Holding it does not produce a new edge.\n
end
