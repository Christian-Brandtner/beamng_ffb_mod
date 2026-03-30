-- ==============================================================
-- beamng_ffb.lua
-- Custom Force Feedback for BeamNG.drive
--
-- Designed for low-torque direct drive wheels (~3.9Nm and up).
-- Shapes BeamNG's raw steering rack force through a soft compression
-- curve so normal driving loads feel weighted and natural, while
-- spikes and violent events are absorbed instead of transmitted.
--
-- INSTALL:
--   Drop this file into:
--     BeamNG.drive/lua/vehicle/
--
-- RECOMMENDED SETTINGS:
--   BeamNG FFB strength : 60–180 (varies by car)
--   BeamNG update rate  : 1000 Hz
--   BeamNG smoothing    : 0–20
--   Wheel driver        : strength 100, all filters off
--
-- TUNING (edit the CFG block below):
--   rackGain  — overall weight. raise if too light, lower if too heavy.
--   tanhScale — peak compression. lower = harder squash of spikes.
-- ==============================================================

local min, max, abs, tanh, clockhp = math.min, math.max, math.abs, math.tanh, os.clockhp
local M                            = {}

-- ── BeamNG required globals ───────────────────────────────
local FFmax                        = 10
M.enableFFB                        = true
M.enableFFBflood                   = false
M.wheelFFBForceCoef                = 150
M.wheelFFBForceCoefLowSpeed        = M.wheelFFBForceCoef
M.wheelFFBForceCoefCurrent         = M.wheelFFBForceCoefLowSpeed
M.wheelPowerSteeringCoef           = 1
M.wheelFFBForceLimit               = FFmax
M.GforceCoef                       = 0
M.hydros                           = {}
M.forceAtWheelNorm                 = 0
M.forceAtDriverNorm                = 0
M.curForceLimitNorm                = 0
M.curForceLimit                    = 0

local wheelFFBSmoothing            = 18
local wheelFFBSmoothing2           = 60
local wheelFFBSmoothing2automatic  = false
local inputFlex                    = {}
local vehicleFFBForceCoef          = 1.0
local responseCurve                = 0
local responseCorrected            = false
local FFBsmooth                    = newExponentialSmoothingT(wheelFFBSmoothing, wheelFFBSmoothing2)
local FFBHydros                    = {}
local FFBRest                      = {}
local FFBRestCount                 = 0
local FFBHydrosExist               = false
local FFBID                        = -1
local curForceLimitSmoother        = newTemporalSmoothingNonLinear(1000)
local FFBperiod                    = 0
local nextDriverUpdate             = 0
local softlockForceCoef            = 0
local softlockDegrees              = 0
local softlockThreshold            = nil
local softlockDamping              = 0
local dtInternal                   = 1
local m1, delta1m1, delta1m1m2
local y1, y2, y2R                  = 0, 0, 0
local overshoot                    = 0
local prevdt                       = 1
local prevWheelPos                 = 0
local virtualWheelAngle            = 0
local virtualWheelVel              = 0
local virtualWheelI                = 0.1
local virtualFriction              = 0.01
local virtualWheelExtTorque        = 0
local virtualWheelEnabled          = false
local virtualWheelT                = math.huge
local sendForceFeedbackFun         = obj.sendForceFeedback
local externalForce                = 0
local hydroCount                   = 0
local ffbHoldActive                = false

-- ==============================================================
-- CONFIGURATION — edit these to tune the feel
-- ==============================================================
local CFG                          = {
    -- Overall weight. Raise to add weight, lower to reduce.
    rackGain  = 1.8,

    -- Peak compression. Lower = harder squash of spikes.
    -- 0.3 = heavy compression   0.6 = light
    tanhScale = 0.35,
    holdScale = 0.3,
}

-- ==============================================================
-- SIGNAL PROCESSOR
-- Takes BeamNG's raw steering rack force, shapes it, returns ±1.
-- BeamNG's own smoothing pipeline handles the rest downstream.
-- ==============================================================
local function ffb_clamp(v, a, b) return max(a, min(b, v)) end
local function ffb_sign(v) return v > 0 and 1 or (v < 0 and -1 or 0) end

local function ffb_process(gameBaseForce)
    local speed = (electrics.values.airspeed or 0) * 3.6
    return tanh(gameBaseForce * CFG.rackGain * ffb_clamp(speed - 3, 0, 1) * CFG.tanhScale)
end

-- ==============================================================
-- BeamNG INFRASTRUCTURE — do not modify below this line
-- ==============================================================

local function turnOffFFBInterfaces()
    if FFBID >= 0 then sendForceFeedbackFun(obj, FFBID, 0, 0, 0, 0) end
end

local function virtualSendForceFeedback(o, id, torque, d, i, f)
    local t           = clockhp()
    local dt2         = max(t - virtualWheelT, 0)
    virtualWheelT     = t
    virtualWheelVel   = virtualWheelVel + dt2 * (virtualWheelExtTorque - torque) / virtualWheelI
    virtualWheelVel   = signApply(virtualWheelVel, max(0, abs(virtualWheelVel) - virtualFriction))
    virtualWheelAngle = clamp(virtualWheelAngle + dt2 * virtualWheelVel, -1, 1)
end

local function getVirtualWheelAngle()
    virtualWheelExtTorque = input.state.steering.val * 7
    return virtualWheelAngle
end

local virtualWheelAngleFun = getVirtualWheelAngle

local function enableVirtualWheel(isEnabled, wheelAngleFun, sendForceFun)
    sendForceFun          = sendForceFun or virtualSendForceFeedback
    wheelAngleFun         = wheelAngleFun or getVirtualWheelAngle
    isEnabled             = isEnabled == nil and true or isEnabled
    M.enableFFB           = isEnabled
    FFBID                 = isEnabled and 0 or -1
    FFBHydrosExist        = isEnabled
    sendForceFeedbackFun  = isEnabled and sendForceFun or obj.sendForceFeedback
    virtualWheelAngleFun  = wheelAngleFun
    virtualWheelEnabled   = isEnabled
    virtualWheelExtTorque = 0
    virtualWheelT         = math.huge
end

local function setExternalForce(force) externalForce = force end

local function toInputSpace(h, state)
    return (state - h.center) * (state > h.center and h.invMultOut or h.invMultIn)
end

local function processResponseCurve(rCurve)
    if tableSize(rCurve) < 2 then
        responseCorrected = false; return
    end
    local maxx, maxy = 0, 0
    for _, p in ipairs(rCurve) do
        if p[1] > maxx then maxx = p[1] end
        if p[2] > maxy then maxy = p[2] end
    end
    if maxx == 0 or maxy == 0 then
        responseCorrected = false; return
    end
    table.insert(rCurve, 1, { 0, 0 })
    for _, p in pairs(rCurve) do
        p[1] = p[1] / maxx; p[2] = p[2] / maxy
    end
    local result = { { 1, 1 } }
    for i = tableSize(rCurve), 1, -1 do
        if rCurve[i][1] < result[1][1] and rCurve[i][2] < result[1][2] then
            table.insert(result, 1, rCurve[i])
        end
    end
    if tableSize(result) < 2 then
        responseCorrected = false; return
    end
    return result
end

local function getDriverForce(force)
    local normForce = abs(force) / FFmax
    local prev, nxt
    for _, v in ipairs(responseCurve) do
        nxt = v
        if v[2] > normForce or v[2] == 1 then break end
        prev = nxt
    end
    local prev2   = prev and prev[2] or 0
    local normRes = prev[1] + (normForce - prev2) * (nxt[1] - (prev and prev[1] or 0)) / (nxt[2] - prev2)
    return signApply(force, normRes * FFmax)
end

local ffbDuringCurFrame  = false
local ffbDuringPrevFrame = false

local function FFBcalc(wheelDispl, wheelPos)
    local gameBaseForce = vehicleFFBForceCoef * wheelDispl * M.wheelPowerSteeringCoef + externalForce
    local holdMult = ffbHoldActive and CFG.holdScale or 1.0
    local forceAtWheel = M.wheelFFBForceCoefCurrent * ffb_process(gameBaseForce) * holdMult

    if FFBID >= 0 and playerInfo.anyPlayerSeated then
        ffbDuringCurFrame = true
        if not ffbDuringPrevFrame then
            FFBsmooth:set(0)
            curForceLimitSmoother:set(0)
        end

        local limit = 10 * M.curForceLimit
        forceAtWheel = FFBsmooth:getWindow(
            max(min(forceAtWheel, limit), -limit),
            wheelFFBSmoothing, wheelFFBSmoothing2
        )

        local nowWall = clockhp()
        if nowWall > nextDriverUpdate then
            forceAtWheel        = ffb_sign(forceAtWheel) * min(abs(forceAtWheel), M.curForceLimit)
            local forceAtDriver = responseCorrected and getDriverForce(forceAtWheel) or forceAtWheel

            softlockThreshold   = softlockThreshold
                or 0.5 * ffb_clamp(softlockDegrees / v.data.input.steeringWheelLock, 1e-10, 1)
            local absWheelPos   = abs(wheelPos)
            local lockForce     = ffb_clamp(1 + (absWheelPos - 1) / softlockThreshold, -1, 1)
            if lockForce >= 0 then
                lockForce = lockForce - min(lockForce,
                    (softlockDamping * max(0, abs(prevWheelPos) - absWheelPos) / physicsDt) ^ 2)
            end
            local signWheelPos = ffb_sign(wheelPos)
            lockForce          = signWheelPos * max(signWheelPos * forceAtDriver, M.curForceLimit * lockForce)
            forceAtDriver      = (1 - softlockForceCoef) * forceAtDriver + softlockForceCoef * lockForce
            forceAtDriver      = ffb_sign(forceAtDriver) * min(abs(forceAtDriver), M.curForceLimit)

            if M.enableFFB then
                sendForceFeedbackFun(obj, FFBID, forceAtDriver, 0, 0, 0)
            end
            nextDriverUpdate    = nowWall + FFBperiod
            M.forceAtDriverNorm = forceAtDriver / FFmax
            M.forceAtWheelNorm  = forceAtWheel / FFmax
        end
    end

    ffbDuringPrevFrame  = ffbDuringCurFrame
    M.curForceLimitNorm = M.curForceLimit / FFmax
    prevWheelPos        = wheelPos
end

local function debugDraw()
    local dtReal = obj:getRealdt()
    if dtReal > 1 / 10 or dtReal < 0.0001 then
        FFBsmooth:set(0)
        curForceLimitSmoother:set(0)
    end
end

local function updateGFX(dt)
    local invPhysSteps = physicsDt / dt
    ffbHoldActive = input.isButtonPressed(14)
    for i = 0, 31 do
        if input.isButtonPressed(i) then
            print("Button pressed: " .. i)
        end
    end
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
            f.offsetDiff = 0; f.offset = offset; f.value = eval + offset
        end
    end
    for i = 1, hydroCount do
        local h = M.hydros[i]
        h.prevstate = h.state
        h.cmd = min(max(inputFlex[h.inputSource].value or 0, h.inputInLimit), h.inputOutLimit) * h.inputFactor
        if h.forceLimit then
            local stress    = obj:getBeamStress(h.bcid) * h.inputFactor
            local absStress = abs(stress)
            if absStress > h.forceLimit then
                inputFlex[h.inputSource].offsetDiff = inputFlex[h.inputSource].offsetDiff
                    + signApply(stress, absStress - h.forceLimit)
                    / (v.data.beams[h.bcid].beamSpring * min(h.multOut, h.multIn))
            end
        end
        if h.cmd == h.inputCenter and h.analogue == false and h.autoCenterRate then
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
        local FFBhcount, hydroPos, simWheelPos = 0, 0, 0
        for i, h in ipairs(FFBHydros) do
            h._inrate, h._outrate = h.inRate * physicsDt, h.outRate * physicsDt
            local hbcid = h.bcid
            if not h.fIsBroken(obj, hbcid) then
                FFBhcount   = FFBhcount + 1
                hydroPos    = hydroPos + toInputSpace(h, h.fgetDisplacement(obj, hbcid) * h.invFFBHydroRefL)
                simWheelPos = simWheelPos + toInputSpace(h, h.state)
            end
        end
        local invDt             = 1 / (dt + 1e-30)
        dtInternal              = 0
        local y0                = y1
        local invN              = 1 / max(1, FFBhcount)
        y1, hydroPos            = simWheelPos * invN, hydroPos * invN
        local prevy2R, prevPred = y2R, y2
        y2                      = electrics.values.steering_input or 0
        y2R                     = y2
        local predDelta         = y2R - prevy2R
        if (hydroPos - y2R) * predDelta >= 0 then
            local pred = min(max(predDelta / (prevPred - prevy2R + 1e-10), 0), 1) * predDelta * dt / (prevdt + 1e-10)
            y2 = y2R + ffb_sign(pred) * max(abs(pred) - overshoot, 0)
        end
        overshoot = 0
        local delta2 = (y2 - prevPred) * invDt
        local delta0 = (y1 - y0) / (prevdt + 1e-10)
        local delta1 = (y2 - y1) * invDt
        if delta1m1 == nil then
            delta1m1 = delta1; delta1m1m2 = delta1; m1 = delta1
        end
        local sign01     = delta0 * delta1 >= 0 and 1 or 0
        local sign12     = delta1 * delta2 >= 0 and 1 or 0
        local alpha      = sign01 * sign12
        m1               = alpha * min(abs(delta1), abs(delta2)) * ffb_sign(delta1)
        local lDelta     = (y1 - hydroPos) * invDt
        local hydroAlpha = (lDelta * delta1 >= 0) and 1 or 0
        local hm0        = hydroAlpha * min(abs(lDelta), abs(delta1)) * ffb_sign(delta1)
        local wheelDispl, simPos
        if dtInternal < dt then
            local t    = dtInternal / dt
            local t2   = t * t
            local t3   = t2 * t
            local h00  = 2 * t3 - 3 * t2 + 1
            local h10  = t3 - 2 * t2 + t
            local h01  = -2 * t3 + 3 * t2
            local h11  = t3 - t2
            wheelDispl = h00 * hydroPos + h10 * hm0 * dt + h01 * y1 + h11 * hm0 * dt
            simPos     = h00 * prevy2R + h10 * delta1m1m2 * dt + h01 * y2R + h11 * delta1m1 * dt
        else
            wheelDispl = hydroPos
            simPos     = prevy2R
        end
        delta1m1m2 = delta1m1
        delta1m1   = delta1
        prevdt     = dt
        FFBcalc(wheelDispl, simPos)
        for i = 1, hydroCount do
            local h  = M.hydros[i]
            local ds = h.smoothrate * dtInternal
            if h.cmd > h.state then
                h.state = min(h.state + ds, h.cmd)
            else
                h.state = max(h.state - ds, h.cmd)
            end
            h.fsetRelDisplacement(obj, h.bcid, h.state)
        end
    else
        for i = 1, hydroCount do
            local h = M.hydros[i]
            h.prevstate = h.state
            h.cmd = min(max(inputFlex[h.inputSource].value or 0, h.inputInLimit), h.inputOutLimit) * h.inputFactor
            if h.cmd >= h.inputCenter then
                h.cmd = h.cOut + h.cmd * h.multOut
            else
                h.cmd = h.cIn + h.cmd * h.multIn
            end
            h.smoothrate = abs(h.state - h.cmd) * invPhysSteps
        end
    end
    ffbDuringCurFrame = false
end

local function update(dt)
    dtInternal = dtInternal + dt
    for i = 1, FFBRestCount do
        local h     = FFBRest[i]
        h.prevstate = h.state
        local cmd   = min(max(inputFlex[h.inputSource].value or 0, h.inputInLimit), h.inputOutLimit) * h.inputFactor
        if cmd >= h.inputCenter then
            cmd = h.cOut + cmd * h.multOut
        else
            cmd = h.cIn + cmd * h.multIn
        end
        if cmd > h.state then
            h.state = min(h.state + h._inrate, cmd)
        else
            h.state = max(h.state - h._outrate, cmd)
        end
        h.fsetRelDisplacement(obj, h.bcid, h.state)
    end
end

local function onFFBConfigChanged(fc)
    if fc then
        M.wheelFFBForceCoef         = fc.forceCoef or 320
        M.wheelFFBForceCoefLowSpeed = M.wheelFFBForceCoef
        M.wheelFFBForceCoefCurrent  = M.wheelFFBForceCoefLowSpeed
        curForceLimitSmoother:set(0)
        M.curForceLimit = FFmax
        local fp = fc.ffbProfile
        if fp then
            FFBID          = 0
            FFBHydrosExist = true
            if fp.enableFFBflood ~= nil then M.enableFFBflood = fp.enableFFBflood end
            if fp.softlockDegrees ~= nil then
                softlockDegrees   = fp.softlockDegrees; softlockThreshold = nil
            end
            if fp.softlockDamping ~= nil then softlockDamping = fp.softlockDamping end
            if fp.torqueDesired and fp.torqueCurrent then
                M.wheelFFBForceLimit = FFmax * ffb_clamp(fp.torqueDesired / fp.torqueCurrent, 0.1, 1)
            end
            M.torqueCurrent = fp.torqueCurrent or 100
            if fp.softlockForce ~= nil then softlockForceCoef = ffb_clamp(fp.softlockForce, 0, 1) end
            if type(input.lowspeedCoefFFB) == "boolean" then fp.lowspeedCoef = input.lowspeedCoefFFB end
            if fp.lowspeedCoef then M.wheelFFBForceCoefLowSpeed = fp.forceCoef / 10 end
            if fp.smoothing ~= nil then wheelFFBSmoothing = fp.smoothing * 0.7 end
            if fp.gforceCoef ~= nil then M.GforceCoef = fp.gforceCoef end
            local frequency = fp.frequency and tonumber(fp.frequency) or 0
            responseCorrected = fp.responseCorrected == true
            if fp.responseCurve ~= nil then responseCurve = fp.responseCurve end
            if responseCorrected then responseCurve = processResponseCurve(responseCurve) end
            wheelFFBSmoothing2automatic = fp.smoothing2automatic ~= false
            if wheelFFBSmoothing2automatic then
                wheelFFBSmoothing2 = max(5000, (500 - wheelFFBSmoothing) * 100 + 5000)
            else
                wheelFFBSmoothing2 = fp.smoothing2 * 109 + 500
            end
            local detFreq   = 1000 / (fc.ffbSendms or (1000 / 60))
            local clampFreq = ffb_clamp(detFreq, 30, 2000)
            local safeFreq  = ffb_clamp(math.floor(clampFreq * 0.5), 30, 400)
            local finalFreq = frequency == 0 and safeFreq or ffb_clamp(frequency, 30, safeFreq)
            FFBperiod       = M.enableFFBflood and 0 or (1 / math.floor(finalFreq + 0.5))
            turnOffFFBInterfaces()
            nextDriverUpdate = clockhp() + FFBperiod
        else
            FFBID = -1
        end
    end
end

local function getFFBConfig()
    return { wheelFFBForceCoef = M.wheelFFBForceCoef }
end

local function setFFBConfig(cfg)
    if cfg.wheelFFBForceCoef ~= nil then
        M.wheelFFBForceCoef         = cfg.wheelFFBForceCoef
        M.wheelFFBForceCoefLowSpeed = M.wheelFFBForceCoef
        M.wheelFFBForceCoefCurrent  = M.wheelFFBForceCoefLowSpeed
    end
end

local function init()
    print("=== CUSTOM FFB LOADED ===")
    if v.data.input and v.data.input.FFBcoef ~= nil then
        vehicleFFBForceCoef = v.data.input.FFBcoef * 1.2
    end
    FFBHydros = {}; FFBRest = {}; M.hydros = {}
    if v.data.hydros then
        for _, h in pairs(v.data.hydros) do
            h.fIsBroken                   = obj.beamIsBroken
            h.fgetDisplacement            = obj.getBeamLength
            h.fsetRelDisplacement         = obj.setBeamLengthRefRatio
            h.fsetRelDeformedDisplacement = obj.setBeamLengthRefDeformedRatio
            h.bcid                        = h.beamCID
            h.invFFBHydroRefL             = 1 / obj:getBeamRefLength(h.bcid)
            h.center                      = 1
            table.insert(M.hydros, h)
        end
    end
    if v.data.torsionHydros then
        for _, h in pairs(v.data.torsionHydros) do
            h.fIsBroken                   = obj.torsionbarIsBroken
            h.fgetDisplacement            = obj.getTorsionbarAngle
            h.fsetRelDisplacement         = obj.setTorsionbarAngle
            h.fsetRelDeformedDisplacement = obj.setTorsionbarAngle
            h.bcid                        = h.cid
            h.invFFBHydroRefL             = 1
            h.center                      = 0
            table.insert(M.hydros, h)
        end
    end
    for _, h in pairs(M.hydros) do
        h.inputCenter   = h.inputCenter * h.inputFactor
        h.inputInLimit  = h.inputInLimit * h.inputFactor
        h.inputOutLimit = h.inputOutLimit * h.inputFactor
        local ifs       = sign2(h.inputFactor)
        if h.inputFactor < 0 then h.inputInLimit, h.inputOutLimit = h.inputOutLimit, h.inputInLimit end
        local inputMiddle = (h.inputOutLimit + h.inputInLimit) * 0.5
        if h.inputCenter >= inputMiddle then
            h.center = h.center + (h.outLimit - 1) * (h.inputCenter - inputMiddle) / (h.inputOutLimit - inputMiddle)
        else
            h.center = h.center - (1 - h.inLimit) * (inputMiddle - h.inputCenter) / (inputMiddle - h.inputInLimit)
        end
        h.multOut     = (h.outLimit - h.center) / (h.inputOutLimit - h.inputCenter)
        h.cOut        = h.center - h.inputCenter * h.multOut
        h.multIn      = (h.center - h.inLimit) / (h.inputCenter - h.inputInLimit)
        h.cIn         = h.center - h.inputCenter * h.multIn
        h.cmd         = h.inputCenter
        h.invMultOut  = 1 / (h.outLimit - h.center) * ifs
        h.invMultIn   = 1 / (h.center - h.inLimit) * ifs
        h._inrate     = h.inRate * physicsDt
        h._outrate    = h.outRate * physicsDt
        h.smoothrate  = math.huge
        h.state       = h.center + 1e-28
        h.inputSource = h.inputSource == "steering" and "steering_input" or h.inputSource
        if h.inputSource == "steering_input" then
            table.insert(FFBHydros, h)
        else
            table.insert(FFBRest, h)
        end
        local iflex              = inputFlex[h.inputSource] or {}
        iflex.minRate            = min(iflex.minRate or math.huge, h.inRate, h.outRate, h.autoCenterRate or h.inRate)
        iflex.maxRate            = max(iflex.maxRate or 0, h.inRate, h.outRate, h.autoCenterRate or h.inRate)
        iflex.offset             = 0; iflex.offsetDiff = 0
        iflex.inLimit            = min(iflex.inLimit or math.huge, h.inputInLimit)
        iflex.outLimit           = max(iflex.outLimit or -math.huge, h.inputOutLimit)
        inputFlex[h.inputSource] = iflex
    end
    hydroCount   = #M.hydros
    FFBRestCount = #FFBRest
    if hydroCount == 0 then
        M.updateGFX = nop; M.update = nop
    end
    M.reset()
end

local function reset()
    if #M.hydros == 0 then
        M.updateGFX = nop; M.update = nop; return
    else
        M.updateGFX = updateGFX; M.update = update
    end
    for _, h in pairs(M.hydros) do
        h.state    = h.center + 1e-28
        h.cmd      = h.inputCenter
        h._inrate  = h.inRate * physicsDt
        h._outrate = h.outRate * physicsDt
    end
    FFBsmooth:set(0)
    curForceLimitSmoother:set(0)
    turnOffFFBInterfaces()
    virtualWheelVel = 0; virtualWheelExtTorque = 0; virtualWheelT = math.huge
end

local function destroy() turnOffFFBInterfaces() end
local function sendHydroStateToGUI() guihooks.trigger('HydrosUpdate', M.state) end
local function sendRPMLeds(rpm, first, red) if FFBID >= 0 then obj:sendRPMLeds(FFBID, rpm, first, red) end end
local function isPhysicsStepUsed() return M.update == update end

M.updateGFX           = updateGFX
M.update              = update
M.init                = init
M.reset               = reset
M.destroy             = destroy
M.debugDraw           = debugDraw
M.sendHydroStateToGUI = sendHydroStateToGUI
M.onFFBConfigChanged  = onFFBConfigChanged
M.getFFBConfig        = getFFBConfig
M.setFFBConfig        = setFFBConfig
M.sendRPMLeds         = sendRPMLeds
M.setExternalForce    = setExternalForce
M.isPhysicsStepUsed   = isPhysicsStepUsed
M.enableVirtualWheel  = enableVirtualWheel

return M
