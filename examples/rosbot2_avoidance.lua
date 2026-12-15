-- Obstacle avoidance with the ROSbot 2 LiDAR: drive forward; when something is closer than
-- 0.5 m within 30 degrees of straight ahead, turn in place away from it.
local SPEED = 30 -- cm/s, the unit of robot.wheels.set_velocity

function init() end

function step()
   local lidar = robot.rosbot2_lidar
   local closest, bearing = math.huge, 0
   for i, range in ipairs(lidar.ranges) do
      local angle = lidar.angle_min + (i - 1) * lidar.angle_increment
      -- Closer than range_min reads +inf, as on the real robot: turning at 0.5 m keeps clear of that
      if math.abs(angle) < math.pi / 6 and range < closest then
         closest, bearing = range, angle
      end
   end
   if closest > 0.5 then
      robot.wheels.set_velocity(SPEED, SPEED)
   elseif bearing > 0 then
      robot.wheels.set_velocity(SPEED, -SPEED) -- obstacle on the left: turn right
   else
      robot.wheels.set_velocity(-SPEED, SPEED)
   end
end

function reset() end

function destroy() end
