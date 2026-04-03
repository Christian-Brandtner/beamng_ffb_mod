-- This Source Code Form is subject to the terms of the bCDDL, v. 1.1.
-- If a copy of the bCDDL was not distributed with this
-- file, You can obtain one at http://beamng.com/bCDDL-1.1.txt

local min, max, abs, sqrt, clockhp = math.min, math.max, math.abs, math.sqrt, os.clockhp
local M                            = {}

local FFmax                        = 10

local CFG                          = {
    rackGain          = 1.8,  -- overall output scale
    tanhScale         = 0.35, -- compression of high rack forces
    holdScale         = 0.3,  -- FFB multiplier when hold button is pressed

    -- boost curve shaping (all in rawForce units, approx ±1.2 max)
    -- deadzone maps to ~0.6Nm torsion bar threshold (was 0.04 = ~1Nm)
    deadzone          = 0.015, -- below this: minimal force, torsion bar not yet twisted
    assistKick        = 5.0,   -- slope through the assist surge region (was 8.0, softer entry)
    assistBlend       = 0.15,  -- rawForce where surge hands off to tanh plateau

    -- driver input detection: continuous analog assist
    assistReturnScale = 0.15, -- target while pushing (15% of full FFB = noticeably light)
    centerThreshold   = 0.02,
    inputCoefRate     = 3.0,  -- same rate both directions, gradual
    inputRestoreRate  = 0.15, -- very slow idle drift back to 1.0 when barely moving

    -- slip energy blending: adds tire lateral load into the force signal
    -- slipEnergy at hard cornering limit is roughly 50k-80k in BeamNG units
    -- slip is added AFTER wheelFFBForceCoefCurrent, so gain is in FFB output units
    -- target: slipE=50000 → ~2.5 FFB units (FFmax=10), so gain = 2.5/50000
    slipGain          = 0.00005, -- raise to feel corners more, lower if too heavy
    -- at limit (~75k slipE) this adds ~3.75 FFB units
    slipSigned        = true,    -- force pushes in direction of steering input

    -- low speed displacement deadzone: kills jitter from hydro hunting at slow speeds
    lowSpeedKph       = 15.0,  -- below this speed the deadzone is fully active
    lowSpeedDeadzone  = 0.003, -- displ smaller than this gets zeroed at low speed
    -- raise if jitter persists, lower if low-speed feel disappears
}

local ffbHoldActive                = false
local driverInputCoef              = 1.0    -- 1.0 = free (full weight), low = pushing (lighter)
local prevSteeringInputFAW         = 0      -- previous steering_input for motion detection
local gfxDt                        = 1 / 60 -- last dt from updateGFX, shared into FFBcalc

-- debug printing
local DBG                          = true
local dbgTimer                     = 0
local dbgLastAssistState           = "free"

local function getSpeedAssistCoef(speedKph)
    if speedKph < 0.8 then
        return 0.30                                     -- parked
    elseif speedKph < 8 then
        return lerp(0.30, 0.15, (speedKph - 0.8) / 7.2) -- drops to easy
    elseif speedKph < 112 then
        return lerp(0.15, 0.35, (speedKph - 8) / 104)   -- slow climb to 70mph
    elseif speedKph < 137 then
        return lerp(0.35, 0.60, (speedKph - 112) / 25)  -- 70-85mph
    elseif speedKph < 177 then
        return lerp(0.60, 1.00, (speedKph - 137) / 40)  -- 85-110mph
    else
        return 1.00                                     -- full force
    end
end

local function ffb_process(rawForce)
    local speedKph     = (electrics.values.airspeed or 0) * 3.6
    local assistCoef   = getSpeedAssistCoef(speedKph)
    local absF         = abs(rawForce)
    local signF        = rawForce >= 0 and 1 or -1

    -- raw bleed-through: always present, represents rack force with full assist
    -- higher value = heavier floor even when assist is active
    -- also determines the weight during snap-back (free state)
    local bleedThrough = absF * 0.5

    local shaped
    if absF < CFG.deadzone then
        shaped = bleedThrough
    elseif absF < CFG.assistBlend then
        local t = (absF - CFG.deadzone) / (CFG.assistBlend - CFG.deadzone)
        shaped = lerp(bleedThrough, CFG.assistBlend * CFG.assistKick, t)
    else
        shaped = math.tanh(absF * CFG.rackGain * assistCoef * CFG.tanhScale)
    end

    -- driverInputCoef applied to full shaped output (not just assist portion)
    -- this gives full range: coef=0.15 → 15% output, coef=1.0 → 100% output
    -- bleedThrough still ensures there's always some minimal road feel
    local minOutput = absF * 0.08 -- absolute floor: tiny bit of feel even at max assist
    shaped = max(minOutput, shaped * driverInputCoef)

    return signF * shaped
end

M.enableFFB                                 = true                      -- will skip the actual FFB requests to the connected hardware
M.enableVibration                           = false
M.enableFFBflood                            = false                     -- will skip the timing checks and run at 2KHz no matter what. intended only for debugging and testing purposes, as this will flood the drivers and cripple pretty much all steering wheels
M.wheelFFBForceCoef                         = 200                       -- regular force coef (at speed)
M.wheelFFBForceCoefLowSpeed                 = M.wheelFFBForceCoef * 0.1 -- force coef used at parking speeds
M.wheelFFBForceCoefCurrent                  = M
    .wheelFFBForceCoefLowSpeed                                          -- updated over time depending on speed (start at parking speed) and AI driver
M.wheelPowerSteeringCoef                    = 1
M.wheelFFBForceLimit                        = FFmax                     -- The FFB steady force limit (in a scale from 0 to FFmax)
local wheelFFBSmoothing, wheelFFBSmoothing2 = 50, 50000
local wheelFFBSmoothing2automatic           = true
M.GforceCoef                                = 0
M.enableThrottleForceFeedback               = true -- enable force feedback for the throttle in gamepad vibration mode
M.enableBrakeForceFeedback                  = true -- enable force feedback for the brake in gamepad vibration mode
local GforceVelCoef                         = 0

M.hydros                                    = {}
local hydroCount                            = 0
M.forceAtWheelNorm                          = 0 -- from 0 to 1
M.forceAtDriverNorm                         = 0 -- from 0 to 1
M.curForceLimitNorm                         = 0 -- from 0 to 1
M.curForceLimit                             = 0 -- spike preventer: resets to zero after spawn/reload/pause/etc events, then gradually grows up to wheelFFBForceLimit in a few seconds

local inputFlex                             = {}

local vehicleFFBForceCoef                   = 1.2
local responseCurve                         = 0
local responseCorrected                     = false
-- local FFBsmooth = newExponentialSmoothing(wheelFFBSmoothing)
local FFBsmooth                             = newExponentialSmoothingT(wheelFFBSmoothing, wheelFFBSmoothing2)
local FFBHydros                             = {}
local FFBRest                               = {}
local FFBRestCount                          = 0
local FFBHydrosExist                        = false
local FFBID                                 = -1 -- >=0 are valid IDs
local FFBID_accelerate                      = -1
local FFBID_brake                           = -1

local curForceLimitSmoother                 = newTemporalSmoothingNonLinear(1000) -- prevent spikes when resetting vehicle (and ideally also when window focus is lost/gained)
local FFBperiod                             = 0                                   -- how small period the steering wheel drivers can cope with, before they crash and burn
local nextDriverUpdate                      = 0                                   -- last time we sent an update to the drivers
local softlockForceCoef                     = 1
local softlockDegrees                       = 40                                  -- in these last degrees of steering range, we apply forces to keep the USB steering wheel within the vlua steering lock. e.g. if driving a 360deg Bolide with a 900deg logitech wheel, then from 320 to 360deg (and beyond) the logitech will start pushing back
local softlockThreshold                     = nil
local softlockDamping                       = 1
local ffbSpeedFast                          = 50 / 3.6
local dtInternal                            = 1
local m1, delta1m1, delta1m1m2
local y1, y2, y2R                           = 0, 0, 0
local overshoot                             = 0
local prevdt                                = 1
local steeringHydro                         = nil
local prevWheelPos                          = 0

-- MARK: Virt. Wheel
local virtualWheelAngle                     = 0
local virtualWheelVel                       = 0
local virtualWheelI                         = 0.1
local virtualFriction                       = 0.01
local virtualWheelExtTorque                 = 0
local virtualWheelEnabled                   = false
local virtualWheelT                         = math.huge
local sendForceFeedbackFun                  = obj.sendForceFeedback
local externalForce                         = 0

local wheelCount                            = 0

local function turnOffFFBInterfaces()
    local function turnOffFFBInterface(id)
        if id >= 0 then
            sendForceFeedbackFun(obj, id, 0, 0, 0, 0)
        end
    end
    turnOffFFBInterface(FFBID)
    turnOffFFBInterface(FFBID_accelerate)
    turnOffFFBInterface(FFBID_brake)
end

local function virtualSendForceFeedback(o, FFBID, torque, dampCoef, inertia, friction)
    local t = clockhp()
    local dt = max(t - virtualWheelT, 0)
    virtualWheelT = t
    virtualWheelVel = virtualWheelVel + dt * (virtualWheelExtTorque - torque) / virtualWheelI
    virtualWheelVel = signApply(virtualWheelVel, max(0, abs(virtualWheelVel) - virtualFriction))
    virtualWheelAngle = clamp(virtualWheelAngle + dt * virtualWheelVel, -1, 1)
end

local function getVirtualWheelAngle()
    virtualWheelExtTorque = input.state.steering.val * 7
    return virtualWheelAngle
end

local virtualWheelAngleFun = getVirtualWheelAngle
local function enableVirtualWheel(isEnabled, wheelAngleFun, sendForceFun)
    sendForceFun = sendForceFun or virtualSendForceFeedback
    wheelAngleFun = wheelAngleFun or getVirtualWheelAngle
    isEnabled = isEnabled == nil and true or isEnabled
    M.enableFFB = isEnabled
    M.enableVibration = false
    FFBID = isEnabled and 0 or -1
    FFBHydrosExist = isEnabled
    sendForceFeedbackFun = isEnabled and sendForceFun or obj.sendForceFeedback
    virtualWheelAngleFun = wheelAngleFun
    virtualWheelEnabled = isEnabled
    virtualWheelExtTorque = 0
    virtualWheelT = math.huge
end

-- enableVirtualWheel()

local function setExternalForce(force)
    externalForce = force
end

local function toInputSpace(h, state)
    return (state - h.center) * (state > h.center and h.invMultOut or h.invMultIn)
end

-- process the response correction curve that getDriverForce will use. happens only once
local function processResponseCurve(rCurve)
    if tableSize(rCurve) < 2 then
        log("W", "", "FFB response functionality disabled due to invalid curve table size: " .. dumps(rCurve))
        responseCorrected = false
        return
    end

    -- find table range (for later normalization)
    local maxx, maxy = 0, 0
    for _, p in ipairs(rCurve) do
        if p[1] > maxx then maxx = p[1] end
        if p[2] > maxy then maxy = p[2] end
    end
    if maxx == 0 or maxy == 0 then
        log("W", "", "FFB response functionality disabled due to flat curve: " .. dumps(rCurve))
        responseCorrected = false
        return
    end

    -- normalize table, from 0..N to 0..1
    table.insert(rCurve, 1, { 0, 0 })
    for i, p in pairs(rCurve) do
        p[1] = p[1] / maxx
        p[2] = p[2] / maxy
    end

    -- convert into strictly increasing values. this also removes initial force deadzone, and rectifies any ending downslope
    local result = { { 1, 1 } }
    for i = tableSize(rCurve), 1, -1 do
        if rCurve[i][1] < result[1][1] and rCurve[i][2] < result[1][2] then
            table.insert(result, 1, rCurve[i])
        end
    end

    if tableSize(result) < 2 then
        log("W", "", "FFB response functionality disabled due to invalid normalized curve: " .. dumps(result))
        responseCorrected = false
        return
    end
    return result
end

-- use response correction table to figure out what value to feed the drivers with
local function getDriverForce(force)
    local normForce = math.abs(force) / FFmax
    local prev
    local nxt
    -- find current section (previous and next datapoint) in response curve
    for _, v in ipairs(responseCurve) do
        local v2 = v[2]
        nxt = v
        if v2 > normForce or v2 == 1 then break end
        prev = nxt
    end
    -- map from desired wheel force, to necessary driver force, after taking into account hardware response
    local prev2 = prev and prev[2] or 0
    local normResult = prev[1] + (normForce - prev2) * (nxt[1] - (prev and prev[1] or 0)) / (nxt[2] - prev2)
    return signApply(force, normResult * FFmax)
end

local ffbDuringCurFrame = false
local ffbDuringPrevFrame = false

local function FFBcalc(wheelDispl, wheelPos)
    local speedKph = (electrics.values.airspeed or 0) * 3.6

    -- low speed deadzone: kill hydro hunting jitter below ~15kph
    local lowSpeedT = clamp(speedKph / CFG.lowSpeedKph, 0, 1)
    local dzActive = CFG.lowSpeedDeadzone * (1 - lowSpeedT)
    if abs(wheelDispl) < dzActive then
        wheelDispl = 0
    end

    -- DRIVER INPUT DETECTION — continuous analog
    -- driverInputCoef smoothly tracks whether driver is pushing or releasing.
    -- No binary states, no timers — just a target that changes with motion direction
    -- and a single lerp rate that makes all transitions equally gradual.
    --
    -- When wheel moves against FFB (driver pushing outward): target = assistReturnScale (low)
    -- When wheel moves with FFB (returning to center): target = 1.0 (full weight)
    -- When near center or not moving: target stays at current value, drifts toward 1.0
    --
    -- The same lerp rate in both directions means corrections mid-return feel natural:
    -- returning at 0.4 → start pushing → smoothly goes back down to 0.2, no snap

    local steeringInput = electrics.values.steering_input or 0
    local ffbDir        = -sign(M.forceAtWheelNorm) -- FFB pushes toward center, negate to get its direction
    local steerDelta    = steeringInput - prevSteeringInputFAW
    local wheelMoving   = sign(steerDelta)
    local nearCenter    = abs(steeringInput) < CFG.centerThreshold
    local movedEnough   = abs(steerDelta) > 0.001

    local targetCoef
    if nearCenter then
        -- near center: restore assist, don't fight the return
        targetCoef = 1.0
    elseif movedEnough and wheelMoving ~= 0 and wheelMoving ~= ffbDir then
        -- wheel moving against FFB: driver is pushing outward → assist (lighter)
        targetCoef = CFG.assistReturnScale
    elseif movedEnough and wheelMoving ~= 0 and wheelMoving == ffbDir then
        -- wheel moving with FFB: freely returning → full weight
        targetCoef = 1.0
    else
        -- not moving much: hold current direction, drift slowly toward 1.0
        targetCoef = min(1.0, driverInputCoef + gfxDt * CFG.inputRestoreRate * 0.1)
    end


    if driverInputCoef >= 0.5 then                                                               -- while wheel is near center, adjust how fast assist kicks in
        driverInputCoef = lerp(driverInputCoef, targetCoef, min(1, gfxDt * CFG.inputCoefRate * 3)) -- when assist is less than 50%, start adding assist fast, then slow down
    else
        driverInputCoef = lerp(driverInputCoef, targetCoef, min(1, gfxDt * CFG.inputCoefRate))
    end

    prevSteeringInputFAW = steeringInput

    -- debug: show when coef crosses meaningful thresholds rather than on binary state
    local assistState = driverInputCoef < 0.6 and "push" or "free"
    if DBG and assistState ~= dbgLastAssistState then
        print(string.format(
            "[ASSIST] %s → %s | steerIn=%.3f ffbDir=%d wheelMov=%d drvCoef=%.2f",
            dbgLastAssistState, assistState, steeringInput, ffbDir, wheelMoving,
            driverInputCoef
        ))
        dbgLastAssistState = assistState
    end

    -- sum total slip energy across all wheels as a rack load proxy
    -- this represents the lateral tire force the rack is actually fighting
    local totalSlipEnergy = 0
    for i = 0, wheelCount - 1 do
        local w = wheels.wheels[i]
        if w then
            totalSlipEnergy = totalSlipEnergy + (w.slipEnergy or 0)
        end
    end

    -- slip contribution is added AFTER wheelFFBForceCoefCurrent multiplication
    -- slipEnergy must NOT go through the 200x coef or it explodes
    -- target: slipE=50000 → ~2.5 FFB units (out of FFmax=10), so gain = 2.5/50000 = 0.00005
    local slipContrib = totalSlipEnergy * CFG.slipGain
    if CFG.slipSigned then
        slipContrib = slipContrib * sign(electrics.values.steering_input or 0)
    end

    local rawForce = vehicleFFBForceCoef * wheelDispl * M.wheelPowerSteeringCoef + externalForce
    local holdMult = ffbHoldActive and CFG.holdScale or 1.0
    local processed = ffb_process(rawForce)
    -- slip scaled by driverInputCoef so assist affects cornering feel too
    -- full weight when free (snap-back), lighter when driver is actively steering
    local forceAtWheel = M.wheelFFBForceCoefCurrent * processed * holdMult + slipContrib * driverInputCoef

    -- debug: show full pipeline so we can verify both fixes
    if DBG and dbgTimer <= 0 then
        local latSlip = 0
        for i = 0, wheelCount - 1 do
            local w = wheels.wheels[i]
            if w then latSlip = latSlip + (w.lastSlip or 0) end
        end
        local rpm = electrics.values.rpmTacho or electrics.values.rpm or -1
        print(string.format(
            "[FFB] spd=%.1fkph rpm=%.0f | displ=%.4f raw=%.4f slip=%.4f | proc=%.4f fAW=%.3f | drvCoef=%.2f | slipE=%.0f",
            speedKph, rpm, wheelDispl, rawForce, slipContrib, processed, forceAtWheel,
            driverInputCoef, totalSlipEnergy
        ))
        dbgTimer = 1.0
    end

    if FFBID >= 0 and playerInfo.anyPlayerSeated then
        ffbDuringCurFrame = true
        if not ffbDuringPrevFrame then
            FFBsmooth:set(0)
            curForceLimitSmoother:set(0)
        end
        -- compute the force that should be output by (and measured at) the steering wheel hardware

        -- filter 'huge' spikes from going into the smoother; otherwise, it'll take a while to come back from that far away (in later calls to FFBsmooth:get)
        -- we use a multiplier value of 10; this way the return value of :get() won't be overly smoothed when driving on the limit, i.e. approaching the limit of ffb, i.e. near curForceLimit and towards it
        -- reminder: FFBsmooth must run at a constant rate, such as 2KHz (replace with a temporal smoother otherwise)
        local limit = 10 * M.curForceLimit
        forceAtWheel = FFBsmooth:getWindow(max(min(forceAtWheel, limit), -limit), wheelFFBSmoothing, wheelFFBSmoothing2) -
            GforceVelCoef * sensors.gx * M.GforceCoef

        -- drivers will struggle if sending too many updates per wall clock second, so we throttle them here (according to FFBperiod)
        local now = clockhp() -- important, this must be wall clock time, not sim time (steering wheel drivers don't care about sim time)
        if now > nextDriverUpdate then
            -- limit how much torque is output at the wheel (following the binding configuration of curForceLimit)
            forceAtWheel = sign(forceAtWheel) * min(abs(forceAtWheel), M.curForceLimit)

            -- figure out the fake number that the drivers want to hear, in order to really output the desired torque at the wheel
            local forceAtDriver = responseCorrected and getDriverForce(forceAtWheel) or forceAtWheel

            -- progressively apply softlock during the last few degrees of steering lock
            softlockThreshold = softlockThreshold or
                0.5 * clamp(softlockDegrees / v.data.input.steeringWheelLock, 1e-10, 1)
            local absWheelPos = abs(wheelPos)
            local lockForce = clamp(1 + (absWheelPos - 1) / softlockThreshold, -1, 1)
            if lockForce >= 0 then
                lockForce = lockForce -
                    min(lockForce, square(softlockDamping * max(0, abs(prevWheelPos) - absWheelPos) / physicsDt))
            end
            local signWheelPos = sign(wheelPos)
            lockForce = signWheelPos * max(signWheelPos * forceAtDriver, M.curForceLimit * lockForce)

            forceAtDriver = (1 - softlockForceCoef) * forceAtDriver + softlockForceCoef * lockForce
            forceAtDriver = sign(forceAtDriver) * min(abs(forceAtDriver), M.curForceLimit)

            -- send update to driver
            if M.enableFFB then
                sendForceFeedbackFun(obj, FFBID, forceAtDriver, 0, 0, 0)
            end
            nextDriverUpdate = now + FFBperiod
            M.forceAtDriverNorm = forceAtDriver / FFmax
            M.forceAtWheelNorm = forceAtWheel / FFmax
        end
    end

    ffbDuringPrevFrame = ffbDuringCurFrame
    M.curForceLimitNorm = M.curForceLimit / FFmax
    prevWheelPos = wheelPos
end

local function debugDraw()
    local dtReal = obj:getRealdt()
    if dtReal > 1 / 10 or dtReal < 0.0001 then -- disable ffb when at less than 10fps, and after pauses. this avoids sudden spikes from accumulated time (e.g. after loading screens, etc)
        FFBsmooth:set(0)
        curForceLimitSmoother:set(0)
    end
end

-- Jerk tracking variables
local totalAcceleration = vec3(0, 0, 0)
local prevTotalAccel = vec3(0, 0, 0)
local poweredWheelIndices = {}
local numberOfPoweredWheels = 0

local timeSinceLastVibrationUpdate = 0

local wheelSlipForceMult = 1
local jerkForceMult = 1
local wheelSlipMin = 15000
local jerkMinX = 50 -- sideways jerk
local jerkMinY = 20 -- forward jerk
local jerkMinZ = 15 -- vertical jerk

local smoothVelocity = vec3()



local function vibrationUpdate(dt)
    local now = clockhp() -- important, this must be wall clock time, not sim time (gamepad drivers don't care about sim time)
    timeSinceLastVibrationUpdate = timeSinceLastVibrationUpdate + dt
    if now > nextDriverUpdate then
        local lateralAcceleration = sensors.gx2
        local longitudinalAcceleration = sensors.gy2
        local verticalAcceleration = sensors.gz2
        totalAcceleration:set(lateralAcceleration, longitudinalAcceleration, verticalAcceleration)

        -- Calculate jerk (rate of change of acceleration)
        local jerkForceX = abs(totalAcceleration.x - prevTotalAccel.x) / timeSinceLastVibrationUpdate
        local jerkForceY = abs(totalAcceleration.y - prevTotalAccel.y) / timeSinceLastVibrationUpdate
        local jerkForceZ = abs(totalAcceleration.z - prevTotalAccel.z) / timeSinceLastVibrationUpdate
        prevTotalAccel:set(totalAcceleration)
        if jerkForceX < jerkMinX then jerkForceX = 0 end
        if jerkForceY < jerkMinY then jerkForceY = 0 end
        if jerkForceZ < jerkMinZ then jerkForceZ = 0 end
        local jerkForce = sqrt(square(jerkForceX) + square(jerkForceY) + square(jerkForceZ))

        smoothVelocity:set(obj:getSmoothRefVelocityXYZ())

        -- Start the vibration at 0.2 of the ffbSpeedFast
        local normalizedSpeed = clamp(smoothVelocity:length() / ffbSpeedFast, 0, 1)
        local stoppedVehicleMultiplier = (normalizedSpeed - 0.2) / 0.8
        stoppedVehicleMultiplier = clamp(stoppedVehicleMultiplier, 0, 1)

        -- add abs trigger
        local absTrigger = 0
        if electrics.values.absActive == 1 and electrics.values.brake > 0 then
            absTrigger = 1
        else
            absTrigger = 0
        end

        local lockedWheels = 0
        local overSpinningWheelsAverageSlip = 0
        local wheelsWithBrake = 0

        local averageSlipEnergy = 0
        local highestSlipEnergy = 0
        local secondHighestSlipEnergy = 0
        for index = 0, wheelCount - 1 do
            local wheel = wheels.wheels[index]

            -- Track the two highest slip energy values
            if wheel.slipEnergy > highestSlipEnergy then
                secondHighestSlipEnergy = highestSlipEnergy
                highestSlipEnergy = wheel.slipEnergy
            elseif wheel.slipEnergy > secondHighestSlipEnergy then
                secondHighestSlipEnergy = wheel.slipEnergy
            end

            local slipRatio = min(
                max(
                    (electrics.values.airspeed - abs(wheel.angularVelocityBrakeCouple * wheel.radius * wheel.wheelDir)) /
                    electrics.values.airspeed, 0), 1)
            local hasBrake = wheel.brakeTorque > 0
            local isPowered = poweredWheelIndices[index]

            -- check which wheels are locked up
            if hasBrake and electrics.values.absActive ~= 1 then
                wheelsWithBrake = wheelsWithBrake + 1
                if slipRatio >= 0.1 and hasBrake and electrics.values.brake > 0 then
                    lockedWheels = lockedWheels + slipRatio
                end
            end

            -- check which wheels are over spinning
            if isPowered then
                if isPowered and electrics.values.throttle > 0 and wheel.lastSlip > 4 then
                    overSpinningWheelsAverageSlip = overSpinningWheelsAverageSlip + wheel.lastSlip
                end
            end
        end

        -- calculate relative locked wheels amount and average overSpinning wheels slip
        local lockedWheelsRelative = wheelsWithBrake > 0 and lockedWheels / wheelsWithBrake or 0
        overSpinningWheelsAverageSlip = numberOfPoweredWheels > 0 and
            overSpinningWheelsAverageSlip / numberOfPoweredWheels or
            0

        -- Calculate average of the two highest slip energy values
        averageSlipEnergy = (highestSlipEnergy + secondHighestSlipEnergy) / (wheelCount > 1 and 2 or 1)

        if averageSlipEnergy < wheelSlipMin then
            averageSlipEnergy = 0
        end

        -- set force from slip and jerk using multipliers
        local wheelSlipForce = averageSlipEnergy / 600000 * wheelSlipForceMult
        wheelSlipForce = math.min(wheelSlipForce, 0.2)
        jerkForce = jerkForce / 325 * jerkForceMult

        -- calculate total controller vibration force
        local totalForce = math.min((jerkForce + wheelSlipForce) * M.wheelFFBForceCoef / 100, 1)
        if totalForce > 0 then
            totalForce = math.max(totalForce, 0.008) -- set any force to some minimum value so that the vibration motors definitely activate
        end

        -- add multipliers to the overSpinningWheelsAverageSlip and lockedWheelsRelative
        overSpinningWheelsAverageSlip = overSpinningWheelsAverageSlip / 211
        lockedWheelsRelative = lockedWheelsRelative / 7

        -- set the vibration values
        totalForce = totalForce * stoppedVehicleMultiplier -- force is normalized to 1
        local totalForceBrake = math.min(lockedWheelsRelative * stoppedVehicleMultiplier * M.wheelFFBForceCoef / 100, 1) *
            20 /
            2
        local totalForceAccelerate = math.min(overSpinningWheelsAverageSlip * M.wheelFFBForceCoef / 100, 1) * 23 / 2

        sendForceFeedbackFun(obj, FFBID, totalForce * 10, 0, 0, 0) -- the c++ api expects a value between 0 and 10
        if M.enableThrottleForceFeedback then
            sendForceFeedbackFun(obj, FFBID_accelerate, totalForceAccelerate, 0.24, 1, 1)
        else
            sendForceFeedbackFun(obj, FFBID_accelerate, 0, 0, 0, 0)
        end

        if M.enableBrakeForceFeedback then
            sendForceFeedbackFun(obj, FFBID_brake, totalForceBrake, 0.25, 1, 0)
        else
            sendForceFeedbackFun(obj, FFBID_brake, 0, 0, 0, 0)
        end
        nextDriverUpdate = now + FFBperiod
        timeSinceLastVibrationUpdate = 0
    end
end

local function updateGFX(dt) -- dt in seconds
    gfxDt = dt               -- share with FFBcalc which runs from update() without dt
    local invPhysSteps = physicsDt / dt
    -- ffbHoldActive = input.state.clutch and input.state.clutch.val > 0.5 or false

    if virtualWheelEnabled then
        electrics.values.steering_input = virtualWheelAngleFun()
    end

    for k, f in pairs(inputFlex) do
        local eval = electrics.values[k]
        if eval then
            local offset = f.offset
            if f.offsetDiff ~= 0 and not (k == "steering_input" and FFBID >= 0 and playerInfo.anyPlayerSeated) then
                offset = offset + signApply(f.offsetDiff, min(abs(f.offsetDiff), f.maxRate * dt))
                offset = min(max(offset + eval, f.inLimit), f.outLimit) - eval
            else
                offset = signApply(offset, max(0, abs(offset) - f.minRate * dt))
            end
            f.offsetDiff = 0
            f.offset = offset
            f.value = eval + offset
        end
    end

    -- update the source command value
    for i = 1, hydroCount do
        local h = M.hydros[i]
        h.prevstate = h.state
        h.cmd = min(max(inputFlex[h.inputSource].value or 0, h.inputInLimit), h.inputOutLimit) * h.inputFactor

        -- flex input
        if h.forceLimit then
            local stress = obj:getBeamStress(h.bcid) * h.inputFactor
            local absStress = abs(stress)
            if absStress > h.forceLimit then
                inputFlex[h.inputSource].offsetDiff = inputFlex[h.inputSource].offsetDiff +
                    signApply(stress, absStress - h.forceLimit) /
                    (v.data.beams[h.bcid].beamSpring * min(h.multOut, h.multIn))
            end
        end

        if h.cmd == h.inputCenter and h.analogue == false and h.autoCenterRate then
            -- set autocenter rate
            h._inrate, h._outrate = h.autoCenterRate * physicsDt, h.autoCenterRate * physicsDt
        else
            h._inrate, h._outrate = h.inRate * physicsDt, h.outRate * physicsDt
        end

        if h.cmd >= h.inputCenter then
            h.cmd = h.cOut + h.cmd * h.multOut
        else
            h.cmd = h.cIn + h.cmd * h.multIn
        end

        h.smoothrate = abs(h.state - h.cmd) * invPhysSteps
    end

    if FFBHydrosExist then
        local FFBhcount = 0
        local hydroPos = 0
        local simWheelPos = 0
        for i, h in ipairs(FFBHydros) do
            h._inrate, h._outrate = h.inRate * physicsDt, h.outRate * physicsDt
            local hbcid = h.bcid
            if not h.fIsBroken(obj, hbcid) then
                FFBhcount = FFBhcount + 1
                hydroPos = hydroPos + toInputSpace(h, h.fgetDisplacement(obj, hbcid) * h.invFFBHydroRefL)
                simWheelPos = simWheelPos + toInputSpace(h, h.state)
            end
        end

        local invDt = 1 / (dt + 1e-30)
        dtInternal = 0
        local y0 = y1
        local invFFBCount = 1 / max(1, FFBhcount)
        y1, hydroPos = simWheelPos * invFFBCount, hydroPos * invFFBCount

        local prevy2R, prevPredy2 = y2R, y2
        y2 = electrics.values.steering_input or 0 -- current pos
        y2R = y2

        local predDelta = y2R - prevy2R
        if (hydroPos - y2R) * predDelta >= 0 then
            local pred = min(max(predDelta / (prevPredy2 - prevy2R), 0), 1) * predDelta * dt / (prevdt + 1e-10)
            y2 = y2R + sign(pred) * max(abs(pred) - overshoot, 0)
        end
        overshoot = 0

        local wheelvel = (y2 - prevPredy2) * invDt
        local delta2 = wheelvel
        local delta0 = (y1 - y0) / (prevdt + 1e-30)
        local delta1 = (y2 - y1) * invDt
        m1 = (sign(delta0) + sign(delta1)) *
            min(abs(delta0), abs(delta1), 0.5 * abs((dt * delta0 + prevdt * delta1) / (prevdt + dt + 1e-30)))
        local m2 = (sign(delta1) + sign(delta2)) * min(abs(delta1), abs(delta2), 0.25 * abs(delta1 + delta2))
        delta1m1 = delta1 - m1
        delta1m1m2 = m1 + m2 - 2 * delta1
        prevdt = dt

        -- timed debug
        if DBG then
            dbgTimer = dbgTimer - dt
        end

        GforceVelCoef = min(1, 1 / (abs(wheelvel) + 1))
        M.curForceLimit = curForceLimitSmoother:getWithRate(M.wheelFFBForceLimit, obj:getRealdt(), 1) -- ffb spike preventer after spawn/reload/pause/etc. uses dtReal, since this safety smoother is intended to follow wall time

        local speedT = max(electrics.values.airspeed, abs(electrics.values.wheelspeed)) / ffbSpeedFast
        M.wheelFFBForceCoefCurrent = lerp(M.wheelFFBForceCoefLowSpeed, M.wheelFFBForceCoef, clamp(speedT, 0, 1)) -- approach maxForce as we get closer to the fast speed threshold

        if ai.isDriving() then
            M.wheelFFBForceCoefCurrent = 0 -- free up the wheel while AI is driving
            FFBsmooth:set(0)
            curForceLimitSmoother:set(0)   -- MAYBE REMOVE SO THAT IT LOOKS LIKE WHEEL IS DRIVING ITSELF!!! DEMO MODE??
        end
    end

    -- update electrics steering
    if steeringHydro then
        electrics.values.steering = -toInputSpace(steeringHydro, steeringHydro.state) * v.data.input.steeringWheelLock
    end

    if M.enableFFB and M.enableVibration and playerInfo.anyPlayerSeated then
        vibrationUpdate(dt)
    end

    ffbDuringCurFrame = false
end

local function update(dtSim)
    -- state: the state of the hydro from -1 to 1
    -- cmd the input value
    -- note: state is scaled to the ratio as the last step
    local hydros = M.hydros
    local hcount = hydroCount

    if FFBHydrosExist then
        local FFBhcount = 0
        local hydroPos = 0
        local realWheelPos = 0
        local simWheelPos = 0

        if FFBID >= 0 and playerInfo.anyPlayerSeated then
            hydros, hcount = FFBRest, FFBRestCount -- exclude FFBHydros from hydros
            dtInternal = dtInternal + dtSim
            local t = min(1, dtInternal / max(1e-30, lastDt))
            realWheelPos = y1 + dtInternal * (m1 + t * (delta1m1 + (t - 1) * delta1m1m2))

            for i, h in ipairs(FFBHydros) do
                local hbcid = h.bcid
                if not h.fIsBroken(obj, hbcid) then
                    FFBhcount = FFBhcount + 1
                    hydroPos = hydroPos + toInputSpace(h, h.fgetDisplacement(obj, hbcid) * h.invFFBHydroRefL)
                    simWheelPos = simWheelPos + toInputSpace(h, h.state)
                end

                if h.cmd ~= h.state then -- elide expensive core call
                    local statef = realWheelPos * h.inputFactor
                    if statef >= h.inputCenter then
                        statef = h.cOut + statef * h.multOut
                    else
                        statef = h.cIn + statef * h.multIn
                    end

                    if h.cmd < h.state then
                        h.state = max(h.state - min(h._inrate, max(0, h.state - statef)), h.cmd)
                    else
                        h.state = min(h.state + min(h._outrate, max(0, statef - h.state)), h.cmd)
                    end
                    h.fsetRelDisplacement(obj, h.bcid, h.state)
                end
            end
        end

        local shDif = simWheelPos - hydroPos
        FFBcalc(shDif / max(1, FFBhcount), realWheelPos)

        local rsDif = realWheelPos - simWheelPos
        if (realWheelPos - y2R) * (y2 - realWheelPos) > 0 and rsDif * shDif < 0 then
            overshoot = overshoot + max(0, abs(rsDif) - abs(shDif))
        end
    end

    for i = 1, hcount do
        local h = hydros[i]
        if h.cmd ~= h.state then -- elide expensive core call
            -- slowly approach the desired value
            if h.cmd < h.state then
                h.state = max(h.state - min(h.smoothrate, h._inrate), h.cmd)
            else
                h.state = min(h.state + min(h.smoothrate, h._outrate), h.cmd)
            end
            h.fsetRelDeformedDisplacement(obj, h.bcid, h.state)
        end
    end
end

local function getFFBConfig()
    return {
        forceCoef = M.wheelFFBForceCoef,
        softlockForce = softlockForceCoef,
        smoothing = wheelFFBSmoothing / 0.7,
        smoothing2 = (wheelFFBSmoothing2 - 500) / 109, -- IMPORTANT: these equations exist in 3 places in hydros.lua, 2 places in options.js, and 1 place in bindings.lua
        smoothing2automatic = wheelFFBSmoothing2automatic ~= false,
        gforceCoef = M.GforceCoef,
    }
end

local function setFFBConfig(ffbParams)
    if ffbParams.forceCoef ~= nil then M.wheelFFBForceCoef = ffbParams.forceCoef end
    if ffbParams.softlockForce ~= nil then softlockForceCoef = clamp(ffbParams.softlockForce, 0, 1) end
    if ffbParams.smoothing ~= nil then wheelFFBSmoothing = ffbParams.smoothing * 0.7 end
    if ffbParams.gforceCoef ~= nil then M.GforceCoef = ffbParams.gforceCoef end
    if ffbParams.enableThrottleForceFeedback ~= nil then
        M.enableThrottleForceFeedback = ffbParams
            .enableThrottleForceFeedback
    end
    if ffbParams.enableBrakeForceFeedback ~= nil then M.enableBrakeForceFeedback = ffbParams.enableBrakeForceFeedback end

    wheelFFBSmoothing2automatic = ffbParams.smoothing2automatic ~= false
    -- IMPORTANT: these equations exist in 3 places in hydros.lua, 2 places in options.js, and 1 place in bindings.lua
    if wheelFFBSmoothing2automatic then
        wheelFFBSmoothing2 = max(5000, (500 - wheelFFBSmoothing) * 100 + 5000)
    else
        wheelFFBSmoothing2 = ffbParams.smoothing2 * 109 + 500
    end

    turnOffFFBInterfaces()
end

local function onFFBConfigChanged(newFFBConfig)
    turnOffFFBInterfaces()

    if not virtualWheelEnabled then
        FFBID = -1
    end
    if #FFBHydros ~= 0 and newFFBConfig and newFFBConfig.steering then
        y1 = 0

        FFBHydrosExist = true
        FFBsmooth:set(0)
        curForceLimitSmoother:set(0)
        log("D", "hydros.init", "Response to FFB config request: " .. dumps(newFFBConfig))

        local ffbConfig = newFFBConfig.steering
        local ffbConfig_accelerate = newFFBConfig.accelerate
        local ffbConfig_brake = newFFBConfig.brake

        FFBID = ffbConfig.FFBID or -1
        FFBID_accelerate = ffbConfig_accelerate and ffbConfig_accelerate.FFBID or -1
        FFBID_brake = ffbConfig_brake and ffbConfig_brake.FFBID or -1

        if FFBID >= 0 then
            M.wheelFFBForceLimit = FFmax
            local ffbParams = ffbConfig.ffbParams
            if ffbParams then
                local frequency = 0
                if ffbParams.forceCoef ~= nil then M.wheelFFBForceCoef = ffbParams.forceCoef end
                if ffbParams.isVibrationEnabled ~= nil then M.enableVibration = ffbParams.isVibrationEnabled end
                if ffbParams.enableThrottleForceFeedback ~= nil then
                    M.enableThrottleForceFeedback = ffbParams
                        .enableThrottleForceFeedback
                end
                if ffbParams.enableBrakeForceFeedback ~= nil then
                    M.enableBrakeForceFeedback = ffbParams
                        .enableBrakeForceFeedback
                end
                if ffbParams.torqueDesired and ffbParams.torqueCurrent then
                    M.wheelFFBForceLimit = FFmax *
                        clamp(ffbParams.torqueDesired / ffbParams.torqueCurrent, 0.1, 1)
                end
                M.torqueCurrent = ffbParams.torqueCurrent or 100
                if ffbParams.softlockForce ~= nil then softlockForceCoef = clamp(ffbParams.softlockForce, 0, 1) end
                if type(input.lowspeedCoefFFB) == "boolean" then
                    log("I", "",
                        string.format(
                            "This vehicle's steering hydro has specified a custom lowspeedCoefFFB setting. Overriding the binding setting lowspeedCoef=%s with the hydro setting lowspeedCoef=%s",
                            dumps(ffbParams.lowspeedCoef), dumps(input.lowspeedCoefFFB)))
                    ffbParams.lowspeedCoef = input.lowspeedCoefFFB
                end
                if ffbParams.lowspeedCoef then M.wheelFFBForceCoefLowSpeed = ffbParams.forceCoef / 10 end
                if ffbParams.smoothing ~= nil then wheelFFBSmoothing = ffbParams.smoothing * 0.7 end
                if ffbParams.gforceCoef ~= nil then M.GforceCoef = ffbParams.gforceCoef end
                if ffbParams.frequency ~= nil then frequency = tonumber(ffbParams.frequency) or 0 end
                responseCorrected = ffbParams.responseCorrected == true
                if ffbParams.responseCurve ~= nil then responseCurve = ffbParams.responseCurve end
                if responseCorrected then
                    responseCurve = processResponseCurve(responseCurve)
                end

                if M.enableVibration then
                    FFBHydrosExist = false
                end

                wheelFFBSmoothing2automatic = ffbParams.smoothing2automatic ~= false
                -- IMPORTANT: these equations exist in 3 places in hydros.lua, 2 places in options.js, and 1 place in bindings.lua
                if wheelFFBSmoothing2automatic then
                    wheelFFBSmoothing2 = max(5000, (500 - wheelFFBSmoothing) * 100 + 5000)
                else
                    wheelFFBSmoothing2 = ffbParams.smoothing2 * 109 + 500
                end

                local automaticRate = frequency == 0
                if not ffbConfig.ffbSendms then
                    BNG_LOG_ERR("Automatic measurement of FFB send ms unavailable, using 60Hz as failsafe")
                    ffbConfig.ffbSendms = 1000 / 60
                end
                -- use heuristics to detect a safe update rate for FFB, based on ffbSendms. an excessive rate can overload the drivers and cause strange side effects
                local detectedFrequency = 1000 / ffbConfig.ffbSendms
                local clampedFrequency = clamp(detectedFrequency, 30, 2000)
                local safeFrequency = clamp(math.floor(clampedFrequency * 0.5), 30, 400) -- leave time for actual physics computation too
                local finalFrequency = safeFrequency
                if not automaticRate then
                    finalFrequency = clamp(frequency, 30, 2000)
                    if finalFrequency > safeFrequency then
                        log("W", "",
                            "User has chosen an excessive force feedback update rate of " ..
                            frequency ..
                            " Hz. To avoid severe framerate loss and broken force feedback, the estimated safe rate of " ..
                            safeFrequency .. " Hz will be used instead")
                        finalFrequency = min(safeFrequency, finalFrequency)
                    end
                end
                FFBperiod = M.enableFFBflood and 0 or
                    (1 / math.floor(finalFrequency + 0.5)) -- allow unlimited update in case flood debugging
                log("D", "hydros.init",
                    string.format(
                        "FFB update rate heuristics: potentially supported freq: %5.1f, clamped freq: %5.1f, safe freq: %5.1f",
                        detectedFrequency, clampedFrequency, safeFrequency))
                log("D", "hydros.init",
                    string.format(
                        "FFB settings: requested freq: %5.3f, rate selection mode: %s, final used frequency: %5.3f",
                        frequency, automaticRate and "auto" or "manual", finalFrequency))
                log("D", "hydros.init",
                    string.format("FFB summary: vehicle: %s (id %s), type: '%s', strength: %5.3f, smoothing: %5.3f",
                        dumps(v.data.vehicleDirectory), dumps(obj:getId()), "steering", M.wheelFFBForceCoef,
                        wheelFFBSmoothing))
                turnOffFFBInterfaces()
                nextDriverUpdate = clockhp() + FFBperiod
            else
                FFBID = -1
                log("E", "hydros.init",
                    "Couldn't find ffbParams in ffbconfig: ffbParams: " ..
                    dumps(ffbParams) .. "\nffbConfig.ffbParams: " .. dumps(ffbConfig.ffbParams))
            end
        end
    end
end

-- nop'ed functions
M.updateGFX = updateGFX
M.update = update

local function init()
    if v.data.input and v.data.input.FFBcoef ~= nil then
        vehicleFFBForceCoef = v.data.input.FFBcoef * 1.2
    end

    FFBHydros = {}
    FFBRest = {}
    M.hydros = {}

    if v.data.hydros then
        for _, h in pairs(v.data.hydros) do
            h.fIsBroken = obj.beamIsBroken
            h.fgetDisplacement = obj.getBeamLength
            h.fsetRelDisplacement = obj.setBeamLengthRefRatio
            h.fsetRelDeformedDisplacement = obj.setBeamLengthRefDeformedRatio
            h.bcid = h.beamCID
            h.invFFBHydroRefL = 1 / obj:getBeamRefLength(h.bcid)
            h.center = 1
            table.insert(M.hydros, h)
        end
    end

    if v.data.torsionHydros then
        for _, h in pairs(v.data.torsionHydros) do
            h.fIsBroken = obj.torsionbarIsBroken
            h.fgetDisplacement = obj.getTorsionbarAngle
            h.fsetRelDisplacement = obj.setTorsionbarAngle
            h.fsetRelDeformedDisplacement = obj.setTorsionbarAngle
            h.bcid = h.cid
            h.invFFBHydroRefL = 1
            h.center = 0
            table.insert(M.hydros, h)
        end
    end

    for _, h in pairs(M.hydros) do
        h.inputCenter = h.inputCenter * h.inputFactor
        h.inputInLimit = h.inputInLimit * h.inputFactor
        h.inputOutLimit = h.inputOutLimit * h.inputFactor
        local inputFactorSign = sign2(h.inputFactor)

        if h.inputFactor < 0 then
            h.inputInLimit, h.inputOutLimit = h.inputOutLimit, h.inputInLimit
        end

        local inputMiddle = (h.inputOutLimit + h.inputInLimit) * 0.5
        if h.inputCenter >= inputMiddle then
            h.center = h.center + (h.outLimit - 1) * (h.inputCenter - inputMiddle) / (h.inputOutLimit - inputMiddle)
        else
            h.center = h.center - (1 - h.inLimit) * (inputMiddle - h.inputCenter) / (inputMiddle - h.inputInLimit)
        end

        h.multOut = (h.outLimit - h.center) / (h.inputOutLimit - h.inputCenter)
        h.cOut = h.center - h.inputCenter * h.multOut
        h.multIn = (h.center - h.inLimit) / (h.inputCenter - h.inputInLimit)
        h.cIn = h.center - h.inputCenter * h.multIn
        h.cmd = h.inputCenter
        h.invMultOut = 1 / (h.outLimit - h.center) * inputFactorSign
        h.invMultIn = 1 / (h.center - h.inLimit) * inputFactorSign
        h._inrate = h.inRate * physicsDt
        h._outrate = h.outRate * physicsDt
        h.smoothrate = math.huge

        h.state = h.center + 1e-28 -- so as it initializes correctly

        h.inputSource = h.inputSource == "steering" and "steering_input" or h.inputSource
        if h.inputSource == "steering_input" then
            table.insert(FFBHydros, h)
        else
            table.insert(FFBRest, h)
        end

        if h.inputSource == "steering_input" then
            steeringHydro = h
        end

        local iflex = inputFlex[h.inputSource] or {}
        iflex.minRate = min(iflex.minRate or math.huge, h.inRate, h.outRate, h.autoCenterRate or h.inRate)
        iflex.maxRate = max(iflex.maxRate or 0, h.inRate, h.outRate, h.autoCenterRate or h.inRate)
        iflex.offset = 0
        iflex.offsetDiff = 0
        iflex.inLimit = min(iflex.inLimit or math.huge, h.inputInLimit)
        iflex.outLimit = max(iflex.outLimit or -math.huge, h.inputOutLimit)
        inputFlex[h.inputSource] = iflex
    end
    hydroCount = #M.hydros
    FFBRestCount = #FFBRest

    if hydroCount == 0 then
        M.updateGFX = nop
        M.update = nop
    end

    local poweredWheelNames = powertrain.getPoweredWheelNames()
    table.clear(poweredWheelIndices)
    for index, wheel in pairs(wheels.wheels) do
        if poweredWheelNames[wheel.name] then
            poweredWheelIndices[index] = true
        end
    end
    numberOfPoweredWheels = tableSize(poweredWheelIndices)
    wheelCount = wheels.wheelCount

    M.reset()
end

local function reset()
    if #M.hydros == 0 then
        M.updateGFX = nop
        M.update = nop
        return
    else
        M.updateGFX = updateGFX
        M.update = update
    end

    for _, h in pairs(M.hydros) do
        h.state = h.center + 1e-28 -- so as it initializes correctly
        h.cmd = h.inputCenter
        h._inrate = h.inRate * physicsDt
        h._outrate = h.outRate * physicsDt
    end

    FFBsmooth:set(0)
    curForceLimitSmoother:set(0)

    turnOffFFBInterfaces()
    if FFBID >= 0 then
        --TODO: we should probably set the lastDriverUpdate time here, to prevent momentary overload of drivers
    end

    virtualWheelVel = 0
    virtualWheelExtTorque = 0
    virtualWheelT = math.huge
end

local function destroy()
    turnOffFFBInterfaces()
end

local function sendHydroStateToGUI()
    guihooks.trigger('HydrosUpdate', M.state);
end

local function sendRPMLeds(currentRPM, rpmFirstLedTurnsOn, rpmRedLine)
    if FFBID >= 0 then
        obj:sendRPMLeds(FFBID, currentRPM, rpmFirstLedTurnsOn, rpmRedLine)
    end
end

local function isPhysicsStepUsed()
    return M.update == update
end

-- vibration debug
local function setWheelSlipForceMultiplier(multiplier) wheelSlipForceMult = multiplier end
local function setJerkForceMultiplier(multiplier) jerkForceMult = multiplier end
local function setWheelSlipMin(min) wheelSlipMin = min end
local function setJerkMin(min) jerkMin = min end
M.setWheelSlipForceMultiplier = setWheelSlipForceMultiplier
M.setJerkForceMultiplier = setJerkForceMultiplier
M.setWheelSlipMin = setWheelSlipMin
M.setJerkMin = setJerkMin

-- public interface
M.init = init
M.reset = reset
M.sendHydroStateToGUI = sendHydroStateToGUI
M.onFFBConfigChanged = onFFBConfigChanged
M.getFFBConfig = getFFBConfig
M.setFFBConfig = setFFBConfig
M.sendRPMLeds = sendRPMLeds
M.setExternalForce = setExternalForce
M.destroy = destroy
M.debugDraw = debugDraw
M.isPhysicsStepUsed = isPhysicsStepUsed
M.enableVirtualWheel = enableVirtualWheel
return M
