-- pi_watchdog.lua: LAND if the Pi stops talking while the drone flies itself (GUIDED).
--
-- Why: ArduPilot's own GCS failsafe (FS_GCS_ENABLE) can't see a dead Pi on the T27. The ELRS
-- receiver sends the pilot's sticks as RC_CHANNELS_OVERRIDE from sysid 255 (= SYSID_MYGCS), and
-- ArduCopter 4.6.3 counts every one of those as "GCS seen", so with the radio on the failsafe
-- never fires. This script watches MAVROS's own heartbeat instead (MAV_TYPE_ONBOARD_CONTROLLER,
-- sent at 1 Hz by the sys_status plugin; nothing else on the drone sends that type).
--
-- Only acts when armed in GUIDED (the mission nodes' mode). The pilot's modes (LOITER, ALT_HOLD,
-- STABILIZE) are never touched; after the switch to LAND the pilot can still take over with SC.
-- Timeout = FS_GCS_TIMEOUT (5 s on the T27).
--
-- Install: SD card APM/scripts/pi_watchdog.lua, SCR_ENABLE 1, reboot. Boot message: "PiWD: running".

local MODE_GUIDED = 4
local MODE_LAND = 9
local MAV_TYPE_ONBOARD_CONTROLLER = 18
local HEARTBEAT = 0
local CRITICAL, WARNING, INFO = 2, 4, 6

mavlink:init(8, 1)
mavlink:register_rx_msgid(HEARTBEAT)

local last_ms = nil    -- last Pi heartbeat (ms since boot)
local lost = false     -- "Pi lost" already reported
local fired = false    -- already switched to LAND in this GUIDED stint

local function timeout_ms()
  local t = param:get('FS_GCS_TIMEOUT')
  if not t or t <= 0 then t = 5 end
  return t * 1000
end

local function update()
  local now = millis():tofloat()

  -- Drain received heartbeats. msg is the mavlink_message_t struct: checksum(2) magic len
  -- incompat compat seq sysid compid msgid(3), payload from byte 13; HEARTBEAT type is payload byte 4.
  while true do
    local msg = mavlink:receive_chan()
    if not msg then break end
    local sysid, compid = string.unpack('<BB', msg, 8)
    if string.unpack('<B', msg, 17) == MAV_TYPE_ONBOARD_CONTROLLER then
      if last_ms == nil then
        gcs:send_text(INFO, string.format('PiWD: Pi heartbeat seen (sys %d comp %d)', sysid, compid))
      elseif lost then
        gcs:send_text(INFO, 'PiWD: Pi heartbeat back')
      end
      last_ms = now
      lost = false
    end
  end

  local stale = (last_ms == nil) or (now - last_ms > timeout_ms())
  if stale and last_ms ~= nil and not lost then
    lost = true
    gcs:send_text(WARNING, 'PiWD: Pi heartbeat lost')
  end

  if arming:is_armed() and vehicle:get_mode() == MODE_GUIDED then
    if stale and not fired then
      fired = true
      gcs:send_text(CRITICAL, 'PiWD: no Pi heartbeat in GUIDED -> LAND')
      vehicle:set_mode(MODE_LAND)
    end
  else
    fired = false
  end

  return update, 100
end

gcs:send_text(INFO, 'PiWD: running')
return update, 1000
