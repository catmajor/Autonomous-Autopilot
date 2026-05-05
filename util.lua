function wrap(angle)
  return (angle + math.pi) % (2 * math.pi) - math.pi
end

function clamp(value, min, max)
  return math.max(min, math.min(max, value))
end

