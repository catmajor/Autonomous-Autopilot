local chacha20 = require("subsystems/ccryptolib/chacha20")
local sha256 = require("subsystems/ccryptolib/sha256")

local function loadEnv(path)
  local file = fs.open(path, "r")
  if not file then return nil end
  local env = {}

  for line in file.readAll():gmatch("[^\r\n]+") do
    if line ~= "" and not line:match("^%s*#") then
      local key, value = line:match("^%s*([%w_]+)%s*=%s*(.*)%s*$")
      if key then
        env[key] = value
      end
    end
  end

  file.close()
  return env
end

local function u32_to_bytes(n)
  return string.char(
    bit32.band(bit32.rshift(n, 24), 0xFF),
    bit32.band(bit32.rshift(n, 16), 0xFF),
    bit32.band(bit32.rshift(n, 8), 0xFF),
    bit32.band(n, 0xFF)
  )
end

local function u64_to_bytes(n)
  local hi = math.floor(n / 2 ^ 32)
  local lo = n % 2 ^ 32
  return u32_to_bytes(hi) .. u32_to_bytes(lo)
end

local env = nil

--- Encrypted messaging service using ChaCha20 + SHA-256 authentication.
-- Singleton per computer: provides send/receive/dispatch over rednet.
local EncryptionService = {}
EncryptionService.__index = EncryptionService

function EncryptionService:new(modemString, envLocation, hostName, hostNameListeners)
  if (env ~= nil) then
    error("EncryptionService already initialized")
  end
  self = setmetatable({}, EncryptionService)
  self.modemString = modemString
  self.envLocation = envLocation
  self.hostName = hostName
  self.promises = {}
  self.hostNameListeners = hostNameListeners
  self.hostNameLastSeens = {}
  local start = os.epoch("utc")
  for _, listener in pairs(hostNameListeners) do
    self.hostNameLastSeens[listener] = start
  end
  env = loadEnv(envLocation)
  self.key = sha256.pbkdf2(env["PSK"], env["SALT"], 10)
  rednet.open(modemString)
  rednet.host(env["PROTOCOL"], hostName)
  return self
end

--- Sends an encrypted + authenticated message to the given host.
function EncryptionService:send(receiverHostName, message)
  local timestamp = os.epoch("utc")
  local ts_bytes = "SHI." .. u64_to_bytes(timestamp)
  local cipher = chacha20.crypt(self.key, ts_bytes, message)
  local auth = sha256.digest(self.key .. sha256.digest(cipher .. "|" .. timestamp .. "|" .. self.hostName))
  local packet = {
    recipientName = receiverHostName,
    hostName = self.hostName,
    auth = auth,
    timestamp = timestamp,
    cipher = cipher,
  }
  rednet.broadcast(textutils.serialize(packet), env["PROTOCOL"])
  return true
end

--- Blocking receive with authentication and replay protection.
function EncryptionService:receive(timeout)
  local event, id, message, protocol = os.pullEvent("rednet_message")
  if not id then return nil end
  local packet = textutils.unserialize(message)
  if not packet or packet.recipientName ~= self.hostName then
    return nil
  end
  if not packet.auth or not packet.timestamp or not packet.cipher or not packet.hostName then
    return nil
  end
  if not self.hostNameLastSeens[packet.hostName] then
    return nil
  end
  local ts_bytes = "SHI." .. u64_to_bytes(packet.timestamp)
  local plaintext = chacha20.crypt(self.key, ts_bytes, packet.cipher)
  local expected_auth = sha256.digest(self.key .. sha256.digest(packet.cipher .. "|" .. packet.timestamp .. "|" .. packet.hostName))
  if expected_auth ~= packet.auth then
    return nil
  end
  if packet.timestamp <= self.hostNameLastSeens[packet.hostName] then
    return nil
  end
  return packet.hostName, textutils.unserialize(plaintext)
end

--- Creates a promise for a message from a specific host.
-- Used for request-response patterns (e.g. GPS queries).
function EncryptionService:expect(fromHostName)
  local promise = {
    fulfilled = false,
    sender = nil,
    value = nil,
    _thread = coroutine.running(),
  }
  table.insert(self.promises, {
    from = fromHostName,
    promise = promise,
  })
  return promise
end

--- Non-blocking dispatch: checks for one message and returns (sender, value).
-- Fulfills any matching promise first. Returns nil if consumed by a promise.
function EncryptionService:dispatch()
  local id, message, protocol = rednet.receive(env["PROTOCOL"])
  if not id then return nil end

  local packet = textutils.unserialize(message)
  if not packet or packet.recipientName ~= self.hostName then return nil end
  if not packet.auth or not packet.timestamp or not packet.cipher or not packet.hostName then return nil end
  if not self.hostNameLastSeens[packet.hostName] then return nil end

  local ts_bytes = "SHI." .. u64_to_bytes(packet.timestamp)
  local plaintext = chacha20.crypt(self.key, ts_bytes, packet.cipher)
  local expected_auth = sha256.digest(
    self.key .. sha256.digest(packet.cipher .. "|" .. packet.timestamp .. "|" .. packet.hostName)
  )
  if expected_auth ~= packet.auth then return nil end
  if packet.timestamp <= self.hostNameLastSeens[packet.hostName] then return nil end

  self.hostNameLastSeens[packet.hostName] = packet.timestamp
  local sender = packet.hostName
  local value = textutils.unserialize(plaintext)

  for i, entry in ipairs(self.promises) do
    if entry.from == nil or entry.from == sender then
      entry.promise.fulfilled = true
      entry.promise.sender = sender
      entry.promise.value = value
      table.remove(self.promises, i)
      return nil
    end
  end

  return sender, value
end

return EncryptionService
