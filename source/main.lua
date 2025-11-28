-- PID Controller Demonstration
-- =============================================================

import "CoreLibs/graphics"
import "CoreLibs/timer"

local pd <const> = playdate
local gfx <const> = playdate.graphics

-- Constants
local UPDATE_INTERVAL = 0.05  -- Update every 0.05 seconds (higher resolution)
local TIME_WINDOW = 5.0  -- Show 5 seconds of data
local MAX_POINTS = math.floor(TIME_WINDOW / UPDATE_INTERVAL)  
local LOOP_DURATION = 30.0  -- 30 second recording/playback loop
local LOOP_MAX_POINTS = math.floor(LOOP_DURATION / UPDATE_INTERVAL)
local ORIGINAL_SYSTEM_POSITION = 1000  -- Reset position for each loop (start below typical setpoint)

-- Variable LOAD (can be adjusted with crank)
local LOAD = 1000  -- Default value

-- Crank calibration: Watts per full crank rotation (360 degrees)
local WATTS_PER_ROTATION = 1000  -- Adjustable calibration parameter

-- Recording state machine
local RecordingState = {
    IDLE = 1,
    READY = 2,
    RECORDING = 3,
    RECORDING_COMPLETE = 4,
    PLAYBACK = 5
}
local currentState = RecordingState.IDLE
local recordedLoadProfile = {}  -- Stores 600 points of recorded setpoint
local recordingElapsedTime = 0
local recordingIndex = 0
local lastRecordedLoad = 1000
local playbackElapsedTime = 0
local playbackIndex = 0

-- Experiment tracking
local experimentResults = {}  -- Array of up to 5 experiment results
local currentExperimentParams = nil  -- Snapshot of params at loop start
local parametersChanged = false  -- Flag if params changed during current loop
local showExperimentResults = false  -- Flag to show results modal

-- Chart dimensions (expanded: time series chart)
local CHART_LEFT = 60
local CHART_RIGHT = 390
local CHART_TOP = 10
local CHART_BOTTOM = 160
local CHART_WIDTH = CHART_RIGHT - CHART_LEFT
local CHART_HEIGHT = CHART_BOTTOM - CHART_TOP

-- Power range
local POWER_MIN = 0
local POWER_MAX = 2000

-- PID Controller state (always enabled)
-- Note: PID outputs velocity (W/s) for integrator plant
local Kp = 1.0   -- Proportional gain (velocity per Watt of error)
local Ki = 0.5   -- Integral gain (increased from 0.05 for faster disturbance rejection)
local Kd = 0.5   -- Derivative gain
local errorSum = 0
-- System parameters (adjustable but not recorded)
local timeConstant = 1.0     -- Actuator lag (0-5, default 1)
local asymmetry = 0.0        -- Constant disturbance (-2 to 2, default 0)

-- Parameter selection (0=Kp, 1=Ki, 2=Kd, 3=TimeConstant, 4=Asymmetry)
local selectedParameter = 0

-- Pause and help box state
local paused = false
local showHelpBox = false

--  system dynamics
local x = 1000               -- System position
local vx = 0                 -- System velocity
local controlAction = 0      -- Filtered control output (after time constant)
local prevError = nil        -- Previous error for derivative calculation


-- PID component values
local P_term = 0
local I_term = 0
local D_term = 0
local currentError = 0

-- Data storage
local powerBuffer = {}
local loadBuffer = {}  -- Store target LOAD over time
local currentIndex = 0
local elapsedTime = 0
local lastUpdateTime = 0

-- Rolling average buffers for error and control (5 seconds = 100 samples at 0.05s)
local errorBuffer = {}
local avgBufferSize = 100
local errorBufferIndex = 0

-- PID Controller calculation
local function calculatePID(setpoint, measured, dt)
    -- Calculate error
    local error = setpoint - measured
    currentError = error

    -- Proportional term
    P_term = Kp * error

    -- Integral term with anti-windup
    local windup_lim = 600  -- Allow integral to counter max asymmetry disturbance
    errorSum = errorSum + error * dt
    errorSum = math.max(-windup_lim, math.min(windup_lim, errorSum))
    I_term = errorSum  * Ki -- Integral already includes Ki

    -- Derivative term (derivative of error)
    local derivative = 0
    if prevError ~= nil then
        derivative = (error - prevError) / dt
    end
    D_term = Kd * derivative

    -- Calculate PID output (classic formula)
    local output = P_term + I_term + D_term

    --store error for next loop
    prevError = error
    return output
end

-- Apply time constant filter to PID output (first-order lag)
local function applyTimeConstantFilter(pidOutput, dt)
    if timeConstant == 0 then
        -- No lag - instant response
        controlAction = pidOutput
    else
        -- First-order lag: controlAction approaches pidOutput exponentially
        controlAction = controlAction + (pidOutput - controlAction) * dt / timeConstant
    end
end

-- Update system dynamics (pid-demo model - pure integrator)
local function updateSystemDynamics(dt)
    -- vx = controlAction + asymmetry
    -- x = x + vx * dt
    local scaledAsymmetry = asymmetry * 200

    -- controlAction is velocity command from PID (after time constant filter)
    -- asymmetry is constant velocity disturbance
    vx = controlAction + scaledAsymmetry

    -- Position integrates velocity (Euler method)
    x = x + vx * dt

    -- Clamp to reasonable range
    x = math.max(POWER_MIN, math.min(POWER_MAX, x))
end

-- Generate a power value
local function generatePowerValue()
    -- Return current system position
    return x
end

-- Initialize buffer with data
local function initializeData()
    for i = 1, MAX_POINTS do
        powerBuffer[i] = generatePowerValue()
        loadBuffer[i] = LOAD  -- Initialize with current LOAD
    end
    currentIndex = MAX_POINTS

    -- Initialize rolling average buffers
    for i = 1, avgBufferSize do
        errorBuffer[i] = 0
    end
    errorBufferIndex = avgBufferSize
end

-- Calculate rolling average
local function calculateRollingAverage(buffer)
    local sum = 0
    local count = 0
    for i = 1, avgBufferSize do
        if buffer[i] then
            sum = sum + buffer[i]
            count = count + 1
        end
    end
    if count == 0 then return 0 end
    return sum / count
end

-- Add error value to rolling average buffer (stores absolute error for MAE)
local function addErrorToBuffer(value)
    errorBufferIndex = errorBufferIndex + 1
    if errorBufferIndex > avgBufferSize then
        -- Shift all values left
        for i = 1, avgBufferSize - 1 do
            errorBuffer[i] = errorBuffer[i + 1]
        end
        errorBufferIndex = avgBufferSize
    end
    -- Store absolute error for MAE calculation
    errorBuffer[errorBufferIndex] = math.abs(value)
end


-- Map power value to Y pixel coordinate
local function powerToY(power)
    local ratio = (power - POWER_MIN) / (POWER_MAX - POWER_MIN)
    -- Invert Y (0 at bottom, max at top)
    return CHART_BOTTOM - (ratio * CHART_HEIGHT)
end

-- Map time index to X pixel coordinate
local function indexToX(index)
    local ratio = (index - 1) / (MAX_POINTS - 1)
    return CHART_LEFT + (ratio * CHART_WIDTH)
end

-- Draw chart axes and labels
local function drawAxes()
    -- Y-axis
    gfx.drawLine(CHART_LEFT, CHART_TOP, CHART_LEFT, CHART_BOTTOM)

    -- X-axis
    gfx.drawLine(CHART_LEFT, CHART_BOTTOM, CHART_RIGHT, CHART_BOTTOM)

    -- Y-axis labels (Power)
    local yLabelPositions = {0, 500, 1000, 1500, 2000}
    for _, power in ipairs(yLabelPositions) do
        local y = powerToY(power)
        -- Grid line
        gfx.setLineWidth(1)
        gfx.setColor(gfx.kColorWhite)
        gfx.setDitherPattern(0.5, gfx.image.kDitherTypeBayer4x4)
        gfx.drawLine(CHART_LEFT, y, CHART_RIGHT, y)
        gfx.setColor(gfx.kColorBlack)

        -- Label
        gfx.drawText(power .. "W", 5, y - 8)

        -- Tick mark
        gfx.drawLine(CHART_LEFT - 3, y, CHART_LEFT, y)
    end

    -- X-axis labels (Time) - always show trailing 5 seconds (t-5 to t0)
    local xLabelTimes = {0, 1, 2, 3, 4, 5}

    for _, seconds in ipairs(xLabelTimes) do
        local index = (seconds / TIME_WINDOW) * (MAX_POINTS - 1) + 1
        local x = indexToX(index)

        -- Tick mark
        gfx.drawLine(x, CHART_BOTTOM, x, CHART_BOTTOM + 3)

        -- Label (t-5 to t0)
        local label
        if seconds == 5 then
            label = "t0"
        else
            label = "t" .. (seconds - 5)
        end
        local textWidth = gfx.getTextSize(label)
        gfx.drawText(label, x - textWidth / 2, CHART_BOTTOM + 5)
    end

    -- Title
    gfx.drawTextAligned("Power vs Time", 200, 0, kTextAlignment.center)
end

-- Draw the power time series
local function drawPowerLine()
    -- Draw target LOAD line (dashed)
    gfx.setColor(gfx.kColorBlack)
    gfx.setLineWidth(1)
    gfx.setDitherPattern(0.5, gfx.image.kDitherTypeBayer4x4)

    for i = 2, currentIndex do
        local x1 = indexToX(i - 1)
        local y1 = powerToY(loadBuffer[i - 1])
        local x2 = indexToX(i)
        local y2 = powerToY(loadBuffer[i])

        gfx.drawLine(x1, y1, x2, y2)
    end

    -- Draw actual power line (solid, thicker)
    gfx.setColor(gfx.kColorBlack)
    gfx.setLineWidth(2)

    for i = 2, currentIndex do
        local x1 = indexToX(i - 1)
        local y1 = powerToY(powerBuffer[i - 1])
        local x2 = indexToX(i)
        local y2 = powerToY(powerBuffer[i])

        gfx.drawLine(x1, y1, x2, y2)
    end
end

-- Initialize
initializeData()

-- Update LOAD based on crank input
local function updateLoadFromCrank()
    local crankChange = pd.getCrankChange()

    if crankChange ~= 0 then
        -- Convert crank degrees to watts
        local wattsChange = crankChange * (WATTS_PER_ROTATION / 360.0)
        LOAD = LOAD + wattsChange

        -- Clamp LOAD to stay within plot limits
        LOAD = math.max(POWER_MIN, math.min(POWER_MAX, LOAD))
    end
end

-- Update recording state machine
local function updateRecordingState()
    local crankDocked = pd.isCrankDocked()

    if currentState == RecordingState.IDLE then
        -- IDLE: Default state, constant 1000W
        LOAD = 1000
        if not crankDocked then
            -- Crank undocked → transition to READY
            currentState = RecordingState.READY
        end

    elseif currentState == RecordingState.READY then
        -- READY: Waiting for user to press A to start recording
        LOAD = 1000
        if crankDocked then
            -- Crank docked → back to IDLE
            currentState = RecordingState.IDLE
        elseif pd.buttonJustPressed(pd.kButtonA) then
            -- A pressed → start RECORDING
            currentState = RecordingState.RECORDING
            recordingElapsedTime = 0
            recordingIndex = 0
            recordedLoadProfile = {}
            lastRecordedLoad = LOAD

            -- Reset experiment results for new profile
            experimentResults = {}
            currentExperimentParams = nil
            parametersChanged = false
        end

    elseif currentState == RecordingState.RECORDING then
        -- RECORDING: Record crank adjustments
        -- LOAD is updated by updateLoadFromCrank() in main loop

        if crankDocked then
            -- Crank docked early → fill rest of profile and transition to PLAYBACK
            -- Fill remaining slots with last recorded value
            for i = recordingIndex + 1, LOOP_MAX_POINTS do
                recordedLoadProfile[i] = lastRecordedLoad
            end

            -- Transition to PLAYBACK
            currentState = RecordingState.PLAYBACK
            playbackElapsedTime = 0
            playbackIndex = 0

            -- Reset system for playback
            x = ORIGINAL_SYSTEM_POSITION
            vx = 0
            controlAction = 0
            errorSum = 0
            prevError = nil
        end

    elseif currentState == RecordingState.RECORDING_COMPLETE then
        -- RECORDING_COMPLETE: Waiting for crank to be re-docked
        if crankDocked then
            -- Crank docked → transition to PLAYBACK
            currentState = RecordingState.PLAYBACK
        elseif not crankDocked then
            -- If user undocks crank again without docking, could restart recording
            -- For now, just wait - message will show "recording complete, please re-dock"
            -- Alternative: could transition to READY to restart recording immediately
        end

    elseif currentState == RecordingState.PLAYBACK then
        -- PLAYBACK: Loop through recorded profile
        if not crankDocked then
            -- Crank undocked → restart recording
            currentState = RecordingState.READY
        end
    end
end


-- Handle PID control inputs
local function handlePIDControls()
    -- A button: Toggle pause
    if (pd.buttonJustPressed(pd.kButtonA)) and (currentState ~= RecordingState.RECORDING) then
        paused = not paused
    end

    -- B button: Toggle help box
    if pd.buttonJustPressed(pd.kButtonB) then
        showHelpBox = not showHelpBox
        return
    end

    -- Left/Right: Select parameter
    if pd.buttonJustPressed(pd.kButtonLeft) then
        selectedParameter = selectedParameter - 1
        if selectedParameter < 0 then selectedParameter = 4 end
    elseif pd.buttonJustPressed(pd.kButtonRight) then
        selectedParameter = selectedParameter + 1
        if selectedParameter > 4 then selectedParameter = 0 end
    end

    -- Up/Down: Adjust selected parameter
    if pd.buttonIsPressed(pd.kButtonUp) then
        if selectedParameter == 0 then
            Kp = Kp + 0.01
            Kp = math.min(5.0, Kp)
        elseif selectedParameter == 1 then
            Ki = Ki + 0.01
            Ki = math.min(5.0, Ki)
        elseif selectedParameter == 2 then
            Kd = Kd + 0.01
            Kd = math.min(5.0, Kd)
        elseif selectedParameter == 3 then
            timeConstant = timeConstant + 0.01
            timeConstant = math.min(5.0, timeConstant)
        elseif selectedParameter == 4 then
            asymmetry = asymmetry + 0.01
            asymmetry = math.min(2.0, asymmetry)
        end
        -- Track that PID parameters changed during PLAYBACK for experiment tracking
        -- (TC and Asymmetry are environmental, not tracked)
        if currentState == RecordingState.PLAYBACK and selectedParameter <= 2 then
            parametersChanged = true
        end
    elseif pd.buttonIsPressed(pd.kButtonDown) then
        if selectedParameter == 0 then
            Kp = Kp - 0.01
            Kp = math.max(0.0, Kp)
        elseif selectedParameter == 1 then
            Ki = Ki - 0.01
            Ki = math.max(0.0, Ki)
        elseif selectedParameter == 2 then
            Kd = Kd - 0.01
            Kd = math.max(0.0, Kd)
        elseif selectedParameter == 3 then
            timeConstant = timeConstant - 0.01
            timeConstant = math.max(0.0, timeConstant)
        elseif selectedParameter == 4 then
            asymmetry = asymmetry - 0.01
            asymmetry = math.max(-2.0, asymmetry)
        end
        -- Track that PID parameters changed during PLAYBACK for experiment tracking
        -- (TC and Asymmetry are environmental, not tracked)
        if currentState == RecordingState.PLAYBACK and selectedParameter <= 2 then
            parametersChanged = true
        end
    end
end

-- Handle experiment results modal inputs
local function handleExperimentResults()
    -- A button closes results modal
    if pd.buttonJustPressed(pd.kButtonA) then
        showExperimentResults = false
    end
end

-- Handle help box inputs
local function handleHelpBox()
    -- B button closes help
    if pd.buttonJustPressed(pd.kButtonB) then
        showHelpBox = false
    end
end

-- Draw help box
local function drawHelpBox()
    -- Draw semi-transparent background
    gfx.setColor(gfx.kColorBlack)
    gfx.setDitherPattern(0.5, gfx.image.kDitherTypeBayer4x4)
    gfx.fillRect(0, 0, 400, 240)

    -- Draw help box
    gfx.setColor(gfx.kColorWhite)
    gfx.fillRect(10, 10, 380, 220)
    gfx.setColor(gfx.kColorBlack)
    gfx.drawRect(10, 10, 380, 220)

    -- Help text
    local y = 25
    local lineHeight = 16

    gfx.drawText("*Kp:* Response to current error", 30, y)
    y = y + lineHeight

    gfx.drawText("*Ki:* Eliminates steady-state error", 30, y)
    y = y + lineHeight

    gfx.drawText("*Kd:* Dampens oscillations", 30, y)
    y = y + lineHeight + 3

    gfx.drawText("*TC:* Actuator lag/inertia (0-5)", 30, y)
    y = y + lineHeight

    gfx.drawText("*Asym:* Constant disturbance (-2 to 2)", 30, y)
    y = y + lineHeight + 3

    gfx.drawText("*Recording Mode:*", 30, y)
    y = y + lineHeight
    gfx.drawText("Undock crank > Press A > Record", 30, y)
    y = y + lineHeight
    gfx.drawText("30s profile > Dock to loop/tune", 30, y)
    y = y + lineHeight + 3

    gfx.drawText("*Left/Right:* Select parameter", 30, y)
    y = y + lineHeight

    gfx.drawText("*Up/Down:* Adjust parameter", 30, y)
    y = y + lineHeight

    gfx.drawText("*A:* Pause/Resume", 30, y)
    y = y + lineHeight

    gfx.drawText("*B:* Close help", 30, y)
end

-- Draw experiment results modal
local function drawExperimentResults()
    -- Draw semi-transparent background
    gfx.setColor(gfx.kColorBlack)
    gfx.setDitherPattern(0.5, gfx.image.kDitherTypeBayer4x4)
    gfx.fillRect(0, 0, 400, 240)

    -- Draw results box
    gfx.setColor(gfx.kColorWhite)
    gfx.fillRect(10, 20, 380, 200)
    gfx.setColor(gfx.kColorBlack)
    gfx.drawRect(10, 20, 380, 200)

    -- Title
    gfx.drawTextAligned("PID Tuning Experiment Results", 200, 30, kTextAlignment.center)

    -- Table header
    local headerY = 50
    gfx.drawText("Kp", 60, headerY)
    gfx.drawText("Ki", 150, headerY)
    gfx.drawText("Kd", 240, headerY)
    gfx.drawText("MAE", 310, headerY)

    -- Header underline
    gfx.drawLine(15, headerY + 15, 385, headerY + 15)

    -- Find best result (lowest MAE)
    local bestIndex = nil
    local bestMAE = math.huge
    for i, result in ipairs(experimentResults) do
        if result.MAE < bestMAE then
            bestMAE = result.MAE
            bestIndex = i
        end
    end

    -- Draw results (up to 5 rows)
    local rowY = headerY + 20
    local lineHeight = 18
    for i = #experimentResults, math.max(1, #experimentResults - 4), -1 do  -- Most recent first
        local result = experimentResults[i]
        local isBest = (i == bestIndex)

        -- Draw row data
        gfx.drawText(string.format("%.2f", result.Kp), 60, rowY)
        gfx.drawText(string.format("%.2f", result.Ki), 150, rowY)
        gfx.drawText(string.format("%.2f", result.Kd), 240, rowY)

        -- Highlight best MAE with asterisk
        if isBest then
            gfx.drawText(string.format("%.0fW*", result.MAE), 310, rowY)
        else
            gfx.drawText(string.format("%.0fW", result.MAE), 310, rowY)
        end

        rowY = rowY + lineHeight
    end

    -- Footer
    gfx.drawTextAligned("Press A to continue", 200, 195, kTextAlignment.center)
end

-- Draw state messages
local function drawStateMessages()
    if currentState == RecordingState.READY then
        -- Show READY message
        gfx.setColor(gfx.kColorBlack)
        gfx.setDitherPattern(0.5, gfx.image.kDitherTypeBayer4x4)
        gfx.fillRect(50, 90, 300, 60)

        gfx.setColor(gfx.kColorWhite)
        gfx.fillRect(55, 95, 290, 50)
        gfx.setColor(gfx.kColorBlack)
        gfx.drawRect(55, 95, 290, 50)

        gfx.drawTextAligned("Entering Record Mode", 200, 105, kTextAlignment.center)
        gfx.drawTextAligned("Press A when ready", 200, 120, kTextAlignment.center)

    elseif currentState == RecordingState.RECORDING_COMPLETE then
        -- Show recording complete message
        gfx.setColor(gfx.kColorBlack)
        gfx.setDitherPattern(0.5, gfx.image.kDitherTypeBayer4x4)
        gfx.fillRect(50, 90, 300, 60)

        gfx.setColor(gfx.kColorWhite)
        gfx.fillRect(55, 95, 290, 50)
        gfx.setColor(gfx.kColorBlack)
        gfx.drawRect(55, 95, 290, 50)

        gfx.drawTextAligned("Recording Complete!", 200, 105, kTextAlignment.center)
        gfx.drawTextAligned("Please re-dock the crank", 200, 120, kTextAlignment.center)
    end
end

-- Draw PID info panel
local function drawPIDInfo()


    -- Calculate rolling average for error only (now MAE - Mean Absolute Error)
    local avgError = calculateRollingAverage(errorBuffer)

    -- Error display and countdown timer - centered on top row
    local errorLabel = currentState == RecordingState.PLAYBACK and "MAE" or "Error"
    local errorText = string.format("%s: %.0fW", errorLabel, avgError)

    -- Add countdown for RECORDING and PLAYBACK states
    if currentState == RecordingState.RECORDING then
        local timeRemaining = LOOP_DURATION - recordingElapsedTime
        local countdownText = string.format("Recording: %.1fs", timeRemaining)
        gfx.drawTextAligned(errorText .. "    " .. countdownText, 200, 17, kTextAlignment.center)
    elseif currentState == RecordingState.PLAYBACK then
        local timeRemaining = LOOP_DURATION - playbackElapsedTime
        local countdownText = string.format("Loop: %.1fs", timeRemaining)
        gfx.drawTextAligned(errorText .. "    " .. countdownText, 200, 17, kTextAlignment.center)
    else
        -- No countdown in IDLE/READY/RECORDING_COMPLETE states
        gfx.drawTextAligned(errorText, 200, 17, kTextAlignment.center)
    end

    -- Parameters in a horizontal row
    local paramY = 200
    local paramX = 10
    local lineOfset = 20

    -- Kp
    local kpText = string.format("Kp:%.2f", Kp)
    gfx.drawText(kpText, paramX, paramY)
    if selectedParameter == 0 then
        -- Draw underline
        local textWidth = gfx.getTextSize(kpText)
        gfx.drawLine(paramX, paramY + lineOfset, paramX + textWidth, paramY + lineOfset)
    end

    -- Ki
    paramX = paramX + 70
    local kiText = string.format("Ki:%.2f", Ki)
    gfx.drawText(kiText, paramX, paramY)
    if selectedParameter == 1 then
        -- Draw underline
        local textWidth = gfx.getTextSize(kiText)
        gfx.drawLine(paramX, paramY + lineOfset, paramX + textWidth, paramY + lineOfset)
    end

    -- Kd
    paramX = paramX + 70
    local kdText = string.format("Kd:%.2f", Kd)
    gfx.drawText(kdText, paramX, paramY)
    if selectedParameter == 2 then
        -- Draw underline
        local textWidth = gfx.getTextSize(kdText)
        gfx.drawLine(paramX, paramY + lineOfset, paramX + textWidth, paramY + lineOfset)
    end

    -- Time Constant
    paramX = paramX + 70
    local tcText = string.format("TC:%.2f", timeConstant)
    gfx.drawText(tcText, paramX, paramY)
    if selectedParameter == 3 then
        -- Draw underline
        local textWidth = gfx.getTextSize(tcText)
        gfx.drawLine(paramX, paramY + lineOfset, paramX + textWidth, paramY + lineOfset)
    end

    -- Asymmetry
    paramX = paramX + 70
    local asymText = string.format("Asym:%.2f", asymmetry)
    gfx.drawText(asymText, paramX, paramY)
    if selectedParameter == 4 then
        -- Draw underline
        local textWidth = gfx.getTextSize(asymText)
        gfx.drawLine(paramX, paramY + lineOfset, paramX + textWidth, paramY + lineOfset)
    end
end

-- Main update function
function playdate.update()
    -- Clear screen
    gfx.clear(gfx.kColorWhite)

    -- Handle experiment results modal if active
    if showExperimentResults then
        handleExperimentResults()
        -- Draw normal game first
        drawAxes()
        drawPowerLine()
        drawPIDInfo()
        -- Draw experiment results on top
        drawExperimentResults()
        return
    end

    -- Handle help box if active
    if showHelpBox then
        handleHelpBox()
        -- Draw normal game first
        drawAxes()
        drawPowerLine()
        drawPIDInfo()
        -- Draw help box on top
        drawHelpBox()
        return
    end

    -- Update recording state machine first
    updateRecordingState()

    -- Handle inputs based on state
    if currentState == RecordingState.RECORDING then
        updateLoadFromCrank()
        lastRecordedLoad = LOAD  -- Track last value for early dock
    end
    handlePIDControls()

    -- Only update time series if not paused AND not in modal dialog states
    if not paused and currentState ~= RecordingState.READY and currentState ~= RecordingState.RECORDING_COMPLETE then
        -- Update timing
        local currentTime = pd.getCurrentTimeMilliseconds() / 1000.0
        if lastUpdateTime == 0 then
            lastUpdateTime = currentTime
        end

        local deltaTime = currentTime - lastUpdateTime
        elapsedTime = elapsedTime + deltaTime

        -- Add new data point every UPDATE_INTERVAL seconds
        if elapsedTime >= UPDATE_INTERVAL then
            -- Handle state-specific logic
            if currentState == RecordingState.RECORDING then
                -- Recording: Store setpoint (LOAD) in profile
                recordingIndex = recordingIndex + 1
                recordedLoadProfile[recordingIndex] = LOAD
                recordingElapsedTime = recordingElapsedTime + UPDATE_INTERVAL

                -- Check if 30 seconds reached
                if recordingElapsedTime >= LOOP_DURATION then
                    -- Transition to RECORDING_COMPLETE (waiting for crank re-dock)
                    currentState = RecordingState.RECORDING_COMPLETE
                    playbackElapsedTime = 0
                    playbackIndex = 1

                    -- Reset system for playback
                    x = ORIGINAL_SYSTEM_POSITION
                    vx = 0
                    controlAction = 0
                    errorSum = 0
                    prevError = nil
                end

            elseif currentState == RecordingState.PLAYBACK then
                -- Playback: Read LOAD from profile
                playbackIndex = playbackIndex + 1

                -- Snapshot parameters at start of loop
                if playbackIndex == 2 then  -- Just started loop (index went 1->2)
                    currentExperimentParams = {
                        Kp = Kp,
                        Ki = Ki,
                        Kd = Kd
                    }
                    parametersChanged = false
                end

                if playbackIndex > LOOP_MAX_POINTS then
                    -- Loop completed - check if it was a clean run
                    local avgMAE = calculateRollingAverage(errorBuffer)

                    if not parametersChanged and currentExperimentParams ~= nil then
                        -- Clean loop! Record the result
                        local result = {
                            Kp = currentExperimentParams.Kp,
                            Ki = currentExperimentParams.Ki,
                            Kd = currentExperimentParams.Kd,
                            MAE = avgMAE
                        }

                        -- Add to results array (keep last 5)
                        table.insert(experimentResults, result)
                        if #experimentResults > 5 then
                            table.remove(experimentResults, 1)  -- Remove oldest
                        end

                        -- Show results modal
                        showExperimentResults = true
                    end

                    -- Reset for next loop
                    playbackIndex = 1
                    playbackElapsedTime = 0

                    -- Reset system state
                    x = ORIGINAL_SYSTEM_POSITION
                    vx = 0
                    controlAction = 0
                    errorSum = 0
                    prevError = nil
                end

                LOAD = recordedLoadProfile[playbackIndex] or 1000
                playbackElapsedTime = playbackElapsedTime + UPDATE_INTERVAL
            end

            -- Measure current system position
            local measuredPower = x

            -- Run PID controller with setpoint (LOAD from crank/playback)
            local pidOutput = calculatePID(LOAD, measuredPower, UPDATE_INTERVAL)

            -- Apply time constant filter (first-order lag on control signal)
            applyTimeConstantFilter(pidOutput, UPDATE_INTERVAL)

            -- Update system dynamics (pid-demo model)
            updateSystemDynamics(UPDATE_INTERVAL)

            -- Add error to rolling average buffer
            addErrorToBuffer(currentError)

            -- Add measurement to buffer for display
            currentIndex = currentIndex + 1
            if currentIndex > MAX_POINTS then
                -- Shift all values left
                for i = 1, MAX_POINTS - 1 do
                    powerBuffer[i] = powerBuffer[i + 1]
                    loadBuffer[i] = loadBuffer[i + 1]
                end
                currentIndex = MAX_POINTS
            end
            powerBuffer[currentIndex] = measuredPower
            loadBuffer[currentIndex] = LOAD

            elapsedTime = elapsedTime - UPDATE_INTERVAL
        end

        lastUpdateTime = currentTime
    end

    -- Draw chart
    drawAxes()
    drawPowerLine()

    -- Draw PID info panel
    drawPIDInfo()

    -- Draw state messages (READY prompt, recording timer)
    drawStateMessages()

    -- Show pause indicator
    if paused then
    gfx.drawTextAligned("PAUSED", 200,50, kTextAlignment.center)
    end

    -- Update timers
    pd.timer.updateTimers()
end
