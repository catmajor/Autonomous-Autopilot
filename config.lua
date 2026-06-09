local GPS = require("gps")
local D_STR = {
  altitude = "altitude_sensor_2",
  gimbal = "gimbal_sensor_1",
  yaw = "navigation_table_1",
  velocity = {
    parallel = "velocity_sensor_2",
    perpendicular = "velocity_sensor_4"
  },
  quad = {
    ne = {
      outer = "redstone_relay_34",
      inner = "redstone_relay_37",
    },
    nw = {
      outer = "redstone_relay_33",
      inner = "redstone_relay_38",
    },
    sw = {
      outer = "redstone_relay_35",
      inner = "redstone_relay_39",
    },
    se = {
      outer = "redstone_relay_36",
      inner = "redstone_relay_40",
    },
  },
  --[[
  motors = {
      e = "Create_RotationSpeedController_8",
      w = "Create_RotationSpeedController_7",
  },
  ]]
  cannons = {
    {
      motor = "electric_motor_1",
      bearing = "swivel_bearing_6",
      security = "redstone_relay_43",
      cannons = {
        "cannon_mount_8",
        "cannon_mount_5",
        "bottom"
      }
    }
  },
  monitors = {
    main = "monitor_5"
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
  VELOCITY = {
    PARALLEL = peripheral.wrap(D_STR.velocity.parallel),
    PERPENDICULAR = peripheral.wrap(D_STR.velocity.perpendicular),
  },
  QUAD = {
    NE = {
      OUTER = peripheral.wrap(D_STR.quad.ne.outer),
      INNER = peripheral.wrap(D_STR.quad.ne.inner)
    },
    NW = {
      OUTER = peripheral.wrap(D_STR.quad.nw.outer),
      INNER = peripheral.wrap(D_STR.quad.nw.inner)
    },
    SW = {
      OUTER = peripheral.wrap(D_STR.quad.sw.outer),
      INNER = peripheral.wrap(D_STR.quad.sw.inner)
    },
    SE = {
      OUTER = peripheral.wrap(D_STR.quad.se.outer),
      INNER = peripheral.wrap(D_STR.quad.se.inner)
    }
  },
  MONITORS = {
    MAIN = peripheral.wrap(D_STR.monitors.main)
  },
  CANNONS = {
    {
      MOTOR = peripheral.wrap(D_STR.cannons[1].motor),
      BEARING = peripheral.wrap(D_STR.cannons[1].bearing),
      SECURITY = peripheral.wrap(D_STR.cannons[1].security),
      kp = -math.deg(0.5),
      max_rpm = 96,
      servo_max = math.rad(145),
      servo_min = math.rad(-145),
      pitch_min = math.rad(-90),
      pitch_max = 0,
      muzzle_velocity = 113.58,
      permissible_error = 1.0,
      gravity = {{0.0}, {-20.0}, {0.0}},
      k = 0.2,
      muzzle_len = 30.5,
      id = "cannon_front",
      CANNON_MOUNTS = {
        peripheral.wrap(D_STR.cannons[1].cannons[1]),
        peripheral.wrap(D_STR.cannons[1].cannons[2]),
        peripheral.wrap(D_STR.cannons[1].cannons[3])
       }
    }
  },
  POSITIONING = {
    ENV_PATH = "Autonomous-Autopilot/.env",
    GPS = {
        GPS1 = { HOSTNAME = "gps1", MODEM = "top", PEERS = {"autopilot", "cannon_front"} },
        GPS2 = { HOSTNAME = "gps2", MODEM = "top", PEERS = {"autopilot", "cannon_front"} },
        GPS3 = { HOSTNAME = "gps3", MODEM = "top", PEERS = {"autopilot", "cannon_front"} },
    },
    AUTOPILOT = {
        HOSTNAME   = "autopilot",
        MODEM      = "back",
        PEERS      = {"gps1", "gps2", "gps3", "cannon_front"},
        GPS_OFFSET = {X = 0, Y = -4, Z = -4},
    },
    CANNONS = {
      {
        HOSTNAME = "cannon_front",
        MODEM = "modem_1",
        PEERS = {"autopilot", "gps1", "gps2", "gps3"},
        GPS_OFFSET = {X = 0, Y = -1, Z = 18}
      }
    }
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
      COM = {
        offset_x = 0,
        offset_y = 0
      }
    },
    STABILIZATION = {
      log_to_file = true,
      BASES = {
        NE = 0.0,
        NW = 0.0,
        SE = 0.0,
        SW = 0.0
      },
      ROLL = {
        kp = 0.15,
        ki = 0.0066,
        kd = 0.15,
        log = false
      },
      PITCH = {
        kp = -0.4,
        ki = -0.1,
        kd = -0.4,
        log = false 
      },
      ALT = {
        kp = 0.012, --0.01,
        ki = 0.002,
        kd = 0.012,
        log = false
      },
      V_PARALLEL = {
        kp = -0.004,
        ki = -0.004,
        kd = -0.003,
        log = false
      },
      V_PERPENDICULAR = {
        kp = 0.008,
        ki = 0.008,
        kd = 0.006,
        log = false
      }
    }
  }
}
return D
