-- AER RaceCapture MK4 for embedded-mz shootout (74d06b9).
-- Connect the selected MK4 port to the CCM Teensy's CAN3 bus for 0x666.
-- 0 = MK4 CAN1, 1 = MK4 CAN2. Set the selected port to 500 kbit/s in Setup > CAN Bus.
local CAN_PORT = 0
local FULL_CHANNELS = false -- Set true to register the full map.
assert(CAN_PORT == 0 or CAN_PORT == 1, "Use CAN port 0 or 1")
collectgarbage("setpause", 99)
collectgarbage("setstepmul", 1000)

-- Compile in stages to stay within the MK4 Lua heap.
local compile = loadstring or load
local builder = assert(compile([=[
local compile, state, sections = ...
return function()
    for i = 1, #sections do
        collectgarbage("collect")
        local section = sections[i]
        sections[i] = nil
        local init = assert(compile(section[2], "=AER " .. section[1]))
        init(state)
    end
end
]=], "=AER startup"))

-- Channel rows: Hz, decimals, display range, units, then channel descriptors.
-- A descriptor may include a CCM byte offset + type (:) and a direct frame
-- letter + byte offset + format (/). * marks channels in the compact profile.
-- Shootout leaves shock-travel updates disabled and sends VehState as STATE_OFF.
local channelConfig = [[
50 0 0 1 - RTM:0b*
50 1 0 100 % AppsPct:1p*
50 3 0 5 V BseFrontV:5f* BseRearV:9f* BseAvgV:13f*
50 2 0 76.2 mm ShockRR:17f ShockFR:21f ShockRL:25f ShockFL:29f
10 0 0 65535 kOhm ImdRes:33f/F0u*
10 0 0 65535 - ImdStatus:37w/F4u*
10 1 0 600 V PackVolt:41f/C2v*
10 1 0 100 % PackSOC:49f/C4o*
10 0 0 600 A PackDCL:53f/D0u* PackCCL:57f/D2u*
10 4 0 5 V CellLow:61f/E0l* CellHigh:65f/E2l* CellAvg:69f/E4l*
10 0 0 255 - DtiMode:73b/J0b* DtiFault:111b/M4b* DriveEn:120b/O3b*
10 0 -1 255 - CanMapVer/O7b*
50 1 -360 360 deg MotorPos:78f/J3s
50 0 -100000 100000 eRPM MotorERPM:83f/K0r*
50 1 -100 100 - DtiDuty:87f/K4s
10 0 0 600 V DtiVolt:91f/K6j*
50 1 -600 600 A PackCurr:45f/C0a* TargetIq:74f/J1s DtiAC:95f/L0s* DtiDC:99f/L2s*
10 1 -40 200 C InvTemp:103f/M0s* MotorTemp:107f/M2s*
50 2 -600 600 A FocId:112f/N0q FocIq:116f/N4q
10 1 -600 600 A ACMax:121f/P0s ACAvgMax:125f/P2s ACMin:129f/P4s ACAvgMin:133f/P6s DCMax:137f/Q0s DCAvgMax:141f/Q2s
10 1 -600 600 A DCMin:145f/Q4s DCAvgMin:149f/Q6s
50 0 -128 127 - DtiThrIn:153f/O0c DtiBrkIn:157f/O1c
10 0 0 1 - MotorStill:82b/J5b DtiIn1:161b/O20 DtiIn2:162b/O21 DtiIn3:163b/O22 DtiIn4:164b/O23 DtiOut1:165b/O24
10 0 0 1 - DtiOut2:166b/O25 DtiOut3:167b/O26 DtiOut4:168b/O27 CapTmpLim:169b/O40 DCTmpLim:170b/O41 DriveLim:171b/O42
10 0 0 1 - IgbtAccLim:172b/O43 IgbtTmpLim:173b/O44 DtiVoltLim:174b/O45 MotAccLim:175b/O46 MotTmpLim:176b/O47
10 0 0 1 - RPMMinLim:177b/O50 RPMMaxLim:178b/O51 PowerLim:179b/O52
50 0 0 1 - RTMFrame*
10 0 0 255 - BmsRelay/C5b*
10 0 -40 127 C BmsTempHi/D4c* BmsTempLo/D5c*
10 0 0 255 - BmsCellID/E6b
10 0 0 1 - ImdAlarm/F44*
10 2 -600 600 V ImdHV/G0x*
10 0 0 255 - PccState/A0b* PccError/A1b*
10 2 0 600 V PccAccV/A2h* PccTsV/A4h*
10 0 0 100 % PccPct/A6u*
10 0 0 5 - VehState:181e
10 0 0 1023 - FaultMap:0m*
10 0 0 1 - CCMValid*
10 0 -40 200 C PccTmp1/B0i* PccTmp2/B2i*
10 0 0 1 - PccTmpBit/B40* ChgSafe/H63
10 0 0 255 - ImdRStat/F2b ImdRCount/F3b ImdAct/F6b ImdVCount/G6b ChgSeq/I6b
10 2 -600 600 V ImdNegV/G2x ImdPosV/G4x
10 1 0 600 V ChgCmdV/I0g
10 1 0 204 A ChgCmdCCL/I2k
]]

-- Direct frame keys are in hex; extended keys include the 0x20000000 flag.
-- Lengths are payload bytes. 185 and 306 use bytes 0 through 6.
-- PCC 0x223 carries live signed integer temperatures in C. PccTmpBit is the PCC's threshold flag.
local frameConfig = [[
A 222 8
B 223 5
C 6B0 8
D 6B1 8
E 6B2 8
F 38FF01F4 8
G 38FF03F4 8
H 185 7
I 306 7
J 20001F41 8
K 20002041 8
L 20002141 8
M 20002241 8
N 20002341 8
O 20002441 8
P 20002541 8
Q 20002641 8
]]

onTick = builder(compile, {
    port = CAN_PORT, full = FULL_CHANNELS, channelConfig = channelConfig, frameConfig = frameConfig,
}, {
{"registration", [=[
local out = ...
local channels, snapshot, raw, groups, layouts = {}, {}, {}, {}, {}
local char, byte = string.char, string.byte
for letter, key, length in out.frameConfig:gmatch("(%u) (%x+) (%d+)") do
    local group = byte(letter) - 64
    groups[group] = tonumber(key, 16)
    layouts[group] = char(tonumber(length), group)
end

-- CCM field types: b = byte, w = uint32, f = float32, p = fraction to
-- percent, e = variable-width enum, m = last four bytes (fault bitmap).
for row in out.channelConfig:gmatch("[^\n]+") do
    local hz, decimals, min, max, units, fields = row:match(
        "^(%d+) (%d+) ([-%d.]+) ([-%d.]+) (%S+) (.+)$")
    hz, decimals, min, max = tonumber(hz), tonumber(decimals), tonumber(min), tonumber(max)
    if units == "-" then units = "" end
    if not out.full then hz = math.min(hz, 25) end
    for name, offset, kind, letter, start, format, compact in
        fields:gmatch("(%w+):?(%d*)(%l*)/?(%u?)(%d?)(%w?)(%*?)") do
        if out.full or compact == "*" then
            local index = #channels + 1
            local id = addChannel(name, hz, decimals, min, max, units)
            if id == nil then error("Cannot add channel " .. name) end
            local group = letter == "" and 0 or byte(letter) - 64
            channels[index] = id
            if offset ~= "" then
                snapshot[#snapshot + 1] = char(index, tonumber(offset) + 1, byte(kind), group)
            end
            if group ~= 0 then
                layouts[group] = layouts[group] .. char(index, tonumber(start) + 1) .. format
            end
            if name == "CCMValid" then out.valid = id end
            if name == "RTMFrame" then out.rtm = id end
            if name == "CanMapVer" then out.version = id end
        end
    end
end
for group, key in ipairs(groups) do
    if #layouts[group] > 2 then raw[key] = layouts[group] end
end
out.channels, out.snapshot, out.raw = channels, table.concat(snapshot), raw
out.channelConfig, out.frameConfig = nil, nil
]=]},
{"number decoding", [=[
local out = ...
local floor = math.floor
local function u16(b, i)
    return b[i] + 256 * b[i + 1]
end
local function u32(b, i)
    return u16(b, i) + 65536 * u16(b, i + 2)
end
local function f32(b, i)
    local hi = b[i + 3]
    local exp = (hi % 128) * 2 + floor(b[i + 2] / 128)
    if exp == 255 then return nil end
    local fraction = u16(b, i) + 65536 * (b[i + 2] % 128)
    local sign = hi < 128 and 1 or -1
    if exp == 0 then return sign * fraction * 2 ^ -149 end
    return sign * (1 + fraction / 8388608) * 2 ^ (exp - 127)
end

out.u16, out.u32, out.f32 = u16, u32, f32
]=]},
-- Raw formats: b/c = u8/s8, o/k = u8 x 0.5/0.8. Digits = bit index.
-- u/i = LE u16/s16, a = LE s16 x 0.1, v/h/l = LE u16 x 0.1/0.01/0.0001.
-- g = BE u16 x 0.1, j/s = BE s16 x 1/0.1, r/q = BE s32 x 1/0.01.
-- x = (LE u16 - 32128) x 0.05 for the IMD.
{"wire formats", [=[
local out = ...
local u16, floor = out.u16, math.floor
local function signed(value, half)
    return value < half and value or value - 2 * half
end
local function be16(b, i)
    return 256 * b[i] + b[i + 1]
end
local function be32s(b, i)
    return signed(65536 * be16(b, i) + be16(b, i + 2), 2147483648)
end

local function decode(kind, b, i)
    local value = b[i]
    if kind >= 48 and kind <= 55 then return floor(value / 2 ^ (kind - 48)) % 2 end
    if kind == 98 then return value end -- u8
    if kind == 99 then return signed(value, 128) end -- s8
    if kind == 111 then return value * 0.5 end
    if kind == 107 then return value * 0.8 end
    if kind == 114 then return be32s(b, i) end
    if kind == 113 then return be32s(b, i) * 0.01 end
    if kind == 115 then return signed(be16(b, i), 32768) * 0.1 end
    if kind == 106 then return signed(be16(b, i), 32768) end
    if kind == 103 then return be16(b, i) * 0.1 end
    value = u16(b, i)
    if kind == 97 then return signed(value, 32768) * 0.1 end
    if kind == 105 then return signed(value, 32768) end
    if kind == 104 then return value * 0.01 end
    if kind == 108 then return value * 0.0001 end
    if kind == 118 then return value * 0.1 end
    if kind == 120 then return (value - 32128) * 0.05 end
    return value -- u16
end
out.decode, out.u16 = decode, nil
]=]},
{"snapshot decoder", [=[
local out = ...
local byte = string.byte
local u32, f32 = out.u32, out.f32
local channels, snapshot = out.channels, out.snapshot
local lastRaw = {}
local valid = out.valid
setChannel(valid, 0)

local lastPacket
local function publish(payload, size, now)
    for i = 1, #snapshot, 4 do
        local index, offset, kind, group = byte(snapshot, i, i + 3)
        local last = lastRaw[group]
        -- Prefer a recent direct frame over cached CCM data.
        if last == nil or (now - last) % 4294967296 >= 500 then
            local value
            if kind == 98 then -- b
                value = payload[offset]
            elseif kind == 119 then -- w
                value = u32(payload, offset)
            elseif kind == 101 then -- e
                value = size == 186 and payload[offset] or u32(payload, offset)
            elseif kind == 109 then -- m
                value = u32(payload, size - 3)
            else
                value = f32(payload, offset)
                if kind == 112 and value ~= nil then value = value * 100 end -- p
            end
            if value ~= nil then setChannel(channels[index], value) end
        end
    end
    setChannel(valid, 1)
    lastPacket = now
end

function out.markStale(now)
    if lastPacket and (now - lastPacket) % 4294967296 >= 250 then
        setChannel(valid, 0)
        lastPacket = nil
    end
end

out.lastRaw, out.publish = lastRaw, publish
]=]},
{"ISO-TP reassembly", [=[
local out = ...
local floor, min = math.floor, math.min
local publish = out.publish
local payload = {}
local size, used, sequence, lastFrame = 0, 0, 0, 0

local function receiveTelemetry(b, now)
    local pci = b[1]
    if pci == nil then return end
    local kind = floor(pci / 16)
    local first, count
    if kind == 1 then
        size = 0
        if #b ~= 8 or (b[2] ~= 186 and b[2] ~= 189) or pci ~= 0x10 then return end
        size, used, sequence = b[2], 0, 1
        first, count = 3, 6
    elseif kind == 2 and size > 0 then
        count = min(7, size - used)
        if pci % 16 ~= sequence or #b < count + 1 then
            size = 0
            return
        end
        first, sequence = 2, (sequence + 1) % 16
    else
        return
    end
    for i = 1, count do payload[used + i] = b[first + i - 1] end
    used, lastFrame = used + count, now
    if used == size then
        publish(payload, size, now)
        size = 0
    end
end

function out.checkFrameGap(now)
    if size > 0 and (now - lastFrame) % 4294967296 >= 150 then size = 0 end
end

out.receiveTelemetry = receiveTelemetry
]=]},
{"broadcast decoder", [=[
local out = ...
local channels, raw = out.channels, out.raw
local valueFrom, lastRaw = out.decode, out.lastRaw
local byte = string.byte
local rtm = out.rtm
setChannel(out.version, -1) -- Raw-only; the CCM never populates this byte.

local function decodeRaw(id, ext, b, now)
    -- CCM RTM can inherit DTI frame format and length.
    if id == 0x520 and (b[1] == 0 or b[1] == 1) then
        setChannel(rtm, b[1])
        return
    end

    local key = (ext == 1) and (id + 0x20000000) or id
    local layout = raw[key]
    if not layout then return end
    local length, group = byte(layout, 1, 2)
    if #b < length then return end
    for i = 3, #layout, 3 do
        local index, offset, kind = byte(layout, i, i + 2)
        setChannel(channels[index], valueFrom(kind, b, offset))
    end
    lastRaw[group] = now
end

out.decodeRaw = decodeRaw
]=]},
{"CAN polling", [=[
local out = ...
local CAN_PORT = out.port
local receiveTelemetry, decodeRaw = out.receiveTelemetry, out.decodeRaw
local checkFrameGap, markStale = out.checkFrameGap, out.markStale
setTickRate(500)
function onTick()
    local now = getUptime()
    checkFrameGap(now)
    for _ = 1, 32 do
        local id, ext, data = rxCAN(CAN_PORT, 0)
        if not id then break end
        if id == 0x666 and ext == 0 then
            receiveTelemetry(data, now)
        else
            decodeRaw(id, ext, data, now)
        end
    end
    markStale(now)
end
println(string.format("AER CAN: %d channels registered", #out.channels))
]=]},
})
