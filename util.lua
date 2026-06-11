--- Wraps an angle to the range (-pi, pi].
function wrap(angle)
  return (angle + math.pi) % (2 * math.pi) - math.pi
end

--- Clamps a value between min and max.
function clamp(value, min, max)
  return math.max(min, math.min(max, value))
end

--- Multiplies a matrix and a CC vector in either direction.
-- Supports matrix*vector (column) and vector*matrix (row).
-- Handles 2x2/3x3/4x4 matrices with zero-padding as needed.
function mulVectorMat(a, b)
  local function isMatrix(m)
    return type(m) == "table" and (getmetatable(m) or {}).__name == "matrix"
  end

  local function isVector(v)
    return type(v) == "table" and (getmetatable(v) or {}).__name == "vector"
  end

  if not ((isMatrix(a) and isVector(b)) or (isVector(a) and isMatrix(b))) then
    error("mulVector only supports matrix*vector or vector*matrix")
  end

  local function dim(m)
    if isMatrix(m) then
      if m.rows == 4 and m.columns == 4 then return 4 end
      return 3
    end
    return 3
  end

  local function get(m, r, c)
    if not isMatrix(m) then return nil end
    if r < 1 or c < 1 or r > m.rows or c > m.columns then
      return 0
    end
    return m[r][c]
  end

  local function vecToArr(v, d, isHomogeneous)
    if d == 4 then
      return {v.x, v.y, v.z, 1}
    else
      return {v.x, v.y, v.z}
    end
  end

  local function toVec(t)
    if #t == 4 then
      local w = t[4]
      if w ~= 0 and w ~= 1 then
        return vector.new(t[1] / w, t[2] / w, t[3] / w)
      end
    end
    return vector.new(t[1] or 0, t[2] or 0, t[3] or 0)
  end

  if isMatrix(a) and isVector(b) then
    local d = dim(a)
    local v = vecToArr(b, d, false)
    local out = {}

    for i = 1, d do
      local sum = 0
      for j = 1, d do
        sum = sum + get(a, i, j) * v[j]
      end
      out[i] = sum
    end

    return toVec(out)
  end

  if isVector(a) and isMatrix(b) then
    local d = dim(b)
    local v = vecToArr(a, d, false)
    local out = {}

    for j = 1, d do
      local sum = 0
      for i = 1, d do
        sum = sum + v[i] * get(b, i, j)
      end
      out[j] = sum
    end

    return toVec(out)
  end
end
