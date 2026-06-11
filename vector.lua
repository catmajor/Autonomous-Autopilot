--- 2D vector with basic arithmetic and rotation operations.
local Vector = {}
Vector.__index = Vector

function Vector:new(x, y)
  self = setmetatable({}, Vector)
  self.x = x
  self.y = y
  return self
end

function Vector:print()
  print("X: " .. self.x .. " Y: " .. self.y)
end

function Vector:magnitude()
  if (self.mag == nil) then
    self.mag = math.sqrt(self.x ^ 2 + self.y ^ 2)
  end
  return self.mag
end

function Vector:normal()
  return self / self:magnitude()
end

function Vector:rotate(t)
  return Vector:new(
    self.x * math.cos(t) - self.y * math.sin(t),
    self.x * math.sin(t) + self.y * math.cos(t)
  )
end

--- Rotate using precomputed sin/cos values (avoids redundant trig calls).
function Vector:rotateTransform(sin_, cos_)
  return Vector:new(
    self.x * cos_ - self.y * sin_,
    self.x * sin_ + self.y * cos_
  )
end

function Vector.__sub(a, b)
  return Vector:new(a.x - b.x, a.y - b.y)
end

function Vector.__add(a, b)
  return Vector:new(a.x + b.x, a.y + b.y)
end

function Vector.__mul(a, b)
  if type(a) == "number" then
    a, b = b, a
  end
  if type(b) == "number" then
    return Vector:new(a.x * b, a.y * b)
  end
  return a.x * b.x + a.y * b.y
end

function Vector.__div(a, b)
  if type(a) == "number" or b == 0 then
    error("invalid operands")
  end
  return Vector:new(a.x / b, a.y / b)
end

return Vector
