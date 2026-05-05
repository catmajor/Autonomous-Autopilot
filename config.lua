local GPS = require("gps")
local D_STR = {
  altitude = "altitude_sensor_2",
  gimbal = "gimbal_sensor_3",
  yaw = "navigation_table_0",
  speed = "velocity_sensor_0",
  balloon = {
      ne = "redstone_relay_15",
      nw = "redstone_relay_17",
      sw = "redstone_relay_16",
      se = "redstone_relay_14",
  },
  stabilizers = {
      e = {
          spring = "torsion_spring_0",
          gearshift = "Create_SequencedGearshift_1",
      },
      w = {
          spring = "torsion_spring_1",
          gearshift = "Create_SequencedGearshift_2",
      },
  },
  motors = {
      e = "Create_RotationSpeedController_8",
      w = "Create_RotationSpeedController_7",
  },
  monitors = {
    main = "monitor_0"
  },
  configs = {
    gps ={
      alpha = 1
    }
  }
}
local D = {
  ALTITUDE = peripheral.wrap(D_STR.altitude), 
  GIMBAL = peripheral.wrap(D_STR.gimbal),
  YAW = peripheral.wrap(D_STR.yaw),
  GPS = GPS:new(D_STR.yaw, D_STR.configs.gps.alpha),
  SPEED = peripheral.wrap(D_STR.speed),
  BALLOON = {
      NE = peripheral.wrap(D_STR.balloon.ne),
      NW = peripheral.wrap(D_STR.balloon.nw),
      SW = peripheral.wrap(D_STR.balloon.sw),
      SE = peripheral.wrap(D_STR.balloon.se),
  },
  STABILIZERS = {
      E = {
          SPRING = peripheral.wrap(D_STR.stabilizers.e.spring),
          GEARSHIFT = peripheral.wrap(D_STR.stabilizers.e.gearshift),
      },
      W = {
          SPRING = peripheral.wrap(D_STR.stabilizers.w.spring),
          GEARSHIFT = peripheral.wrap(D_STR.stabilizers.w.gearshift),
      },
  },
  MOTORS = {
      E = peripheral.wrap(D_STR.motors.e),
      W = peripheral.wrap(D_STR.motors.w),
  },
  MONITORS = {
    MAIN = peripheral.wrap(D_STR.monitors.main)
  },
  CONFIGS = {
    AUTOPILOT = {
      kp = 0.6,
      kd = 0,
      stanley_k = 0.05,
      kp_dist = 0.005,
      lookahead = 125,
      front_axle_offset = 250,
      end_error = 10,
      path_len = 2,
      turn_radius = 250,
      COM= {
        offset_x = 0,
        offset_y = 0
      }
    },
    STABILIZATION = {
      ROLL = {
        kp = 0.0016,
        ki = 0.00016,
        kd = 0.01,
        log = false
      },
      PITCH = {
        kp = 0.0031,
        ki = 0.00031,
        kd = 0.02,
        log = false
      },
      ALT = {
        kp = 0.0031,
        ki = 0.00031,
        kd = 0.02,
        log = false
      }

    }
  }
}
return D
