"""Scale-invariant Webots R2025a PROTO and proving-ground world generator.

Reads physical dimensions, masses, limits, and initial poses exclusively from
`terra_description/config/dimensions_*.yaml` plus terrain ratios from
`terra_sim_webots/config/webots_params.yaml` so Phase A (0.5 m) and Phase B
(2.5-4.0 m utility scale) worlds stay strictly synchronized with the URDF.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml

LEG_ORDER: tuple[str, ...] = ("fl", "ml", "rl", "fr", "mr", "rr")


def _fmt(value: float) -> str:
    """Format floating-point numbers cleanly for Webots VRML output."""
    if abs(value) < 1e-12:
        return "0"
    return f"{value:.6f}".rstrip("0").rstrip(".")


def _axis_angle_vrml(axis: tuple[float, float, float], angle: float) -> str:
    """Normalize an (axis, angle) rotation into a clean Webots SFRotation string."""
    ax, ay, az = axis
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-12 or abs(angle) < 1e-12:
        return "0 0 1 0"
    ax, ay, az = ax / norm, ay / norm, az / norm
    if angle < 0.0:
        ax, ay, az = -ax, -ay, -az
        angle = -angle
    return f"{_fmt(ax)} {_fmt(ay)} {_fmt(az)} {_fmt(angle)}"


def _regularize_ode_inertia(
    ixx: float,
    iyy: float,
    izz: float,
    min_ratio: float = 0.25,
    min_floor: float = 2.0e-5,
) -> tuple[float, float, float]:
    """Condition principal inertias for ODE stability (avoid oblong-link edge cases)."""
    i_max = max(ixx, iyy, izz, min_floor)
    floor = max(min_floor, min_ratio * i_max)
    return (max(ixx, floor), max(iyy, floor), max(izz, floor))


def _box_inertia_diag(mass: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Principal moments of inertia (Ixx, Iyy, Izz) of a solid box."""
    factor = mass / 12.0
    return _regularize_ode_inertia(
        factor * (y * y + z * z),
        factor * (x * x + z * z),
        factor * (x * x + y * y),
    )


def _cylinder_inertia_diag(mass: float, radius: float, height: float) -> tuple[float, float, float]:
    """Principal moments of inertia for a Z-axis cylinder (Webots ENU convention)."""
    ixx = mass * (3.0 * radius * radius + height * height) / 12.0
    izz = 0.5 * mass * radius * radius
    return _regularize_ode_inertia(ixx, ixx, izz)


def _cylinder_x_inertia_diag(
    mass: float, radius: float, height: float
) -> tuple[float, float, float]:
    """Principal moments of inertia for an X-aligned cylinder link."""
    ixx = 0.5 * mass * radius * radius
    iyy = mass * (3.0 * radius * radius + height * height) / 12.0
    return _regularize_ode_inertia(ixx, iyy, iyy)


def _pbr_appearance(
    name: str,
    rgb: tuple[float, float, float],
    roughness: float = 0.55,
    metalness: float = 0.15,
) -> str:
    r, g, b = rgb
    return (
        f"PBRAppearance {{\n"
        f"  baseColor {_fmt(r)} {_fmt(g)} {_fmt(b)}\n"
        f"  roughness {_fmt(roughness)}\n"
        f"  metalness {_fmt(metalness)}\n"
        f"}}"
    )


def _indent(block: str, spaces: int) -> str:
    prefix = " " * spaces
    return "\n".join(f"{prefix}{line}" if line else "" for line in block.splitlines())


@dataclass(frozen=True)
class RobotMassSummary:
    """Computed mass breakdown used for validation and chassis CoM fusion."""

    body_rigid_mass_kg: float
    body_com_xyz: tuple[float, float, float]
    total_robot_mass_kg: float


def compute_robot_mass_summary(dims: dict[str, Any]) -> RobotMassSummary:
    """Compute exact fused body mass/CoM (chassis + cargo bay + sensors) and total mass."""
    chassis = dims["chassis"]
    cargo = dims["cargo_bay"]
    sensors = dims["sensors"]
    legs = dims["legs"]
    crane = dims["crane"]
    gripper = dims["gripper"]

    # Rigidly attached body sub-masses expressed in base_link frame
    body_parts = [
        (float(chassis["mass"]), (0.0, 0.0, -0.005)),
        (
            float(cargo["mass"]),
            (
                float(cargo["mount_x"]),
                float(cargo["mount_y"]),
                float(cargo["mount_z"]) + 0.5 * float(cargo["height"]),
            ),
        ),
        (
            float(sensors["imu"]["mass"]),
            (
                float(sensors["imu"]["x"]),
                float(sensors["imu"]["y"]),
                float(sensors["imu"]["z"]),
            ),
        ),
        (
            float(sensors["lidar"]["mass"]),
            (
                float(sensors["lidar"]["x"]),
                float(sensors["lidar"]["y"]),
                float(sensors["lidar"]["z"]),
            ),
        ),
        (
            float(sensors["camera"]["mass"]),
            (
                float(sensors["camera"]["x"]),
                float(sensors["camera"]["y"]),
                float(sensors["camera"]["z"]),
            ),
        ),
    ]

    body_mass = sum(m for m, _ in body_parts)
    com_x = sum(m * p[0] for m, p in body_parts) / body_mass
    com_y = sum(m * p[1] for m, p in body_parts) / body_mass
    com_z = sum(m * p[2] for m, p in body_parts) / body_mass

    legs_mass = 6.0 * (
        float(legs["coxa_mass"]) + float(legs["femur_mass"]) + float(legs["tibia_mass"])
    )
    crane_mass = (
        float(crane["turret_mass"])
        + float(crane["boom_mass"])
        + float(crane["stick_mass"])
        + float(crane["wrist_mass"])
    )
    gripper_mass = float(gripper["palm_mass"]) + 3.0 * (
        float(gripper["proximal_mass"]) + float(gripper["distal_mass"])
    )

    return RobotMassSummary(
        body_rigid_mass_kg=body_mass,
        body_com_xyz=(com_x, com_y, com_z),
        total_robot_mass_kg=body_mass + legs_mass + crane_mass + gripper_mass,
    )


def _render_leg_vrml(prefix: str, mount: dict[str, Any], legs: dict[str, Any]) -> str:
    l1 = float(legs["l1_coxa"])
    l2 = float(legs["l2_femur"])
    l3 = float(legs["l3_tibia"])
    r_foot = float(legs["foot_radius"])
    l3_shaft = max(1e-4, l3 - r_foot)
    coxa_r = float(legs["coxa_radius"])
    femur_w = float(legs["femur_width"])
    femur_t = float(legs["femur_thickness"])
    tibia_r = float(legs["tibia_radius"])

    coxa_m = float(legs["coxa_mass"])
    femur_m = float(legs["femur_mass"])
    tibia_m = float(legs["tibia_mass"])
    effort = float(legs["servo_effort_limit"])
    vel = float(legs["servo_velocity_limit"])
    damping = float(legs["joint_damping"])
    friction = float(legs["joint_friction"])

    lim = legs["limits"]
    q_coxa = float(legs["nominal_stance"]["coxa"])
    q_femur = float(legs["nominal_stance"]["femur"])
    q_tibia = float(legs["nominal_stance"]["tibia"])

    coxa_i = _cylinder_x_inertia_diag(coxa_m, coxa_r, l1)
    femur_i = _box_inertia_diag(femur_m, l2, femur_t, femur_w)
    tibia_i = _cylinder_x_inertia_diag(tibia_m, tibia_r, l3_shaft)

    coxa_rot = _axis_angle_vrml((0.0, 0.0, 1.0), q_coxa)
    femur_rot = _axis_angle_vrml((0.0, -1.0, 0.0), q_femur)
    tibia_rot = _axis_angle_vrml((0.0, -1.0, 0.0), q_tibia)
    mount_rot = _axis_angle_vrml((0.0, 0.0, 1.0), float(mount["yaw"]))

    return f"""Pose {{
  translation {_fmt(float(mount['x']))} {_fmt(float(mount['y']))} {_fmt(float(mount['z']))}
  rotation {mount_rot}
  children [
    HingeJoint {{
      jointParameters HingeJointParameters {{
        axis 0 0 1
        anchor 0 0 0
        position {_fmt(q_coxa)}
        dampingConstant {_fmt(damping)}
        staticFriction {_fmt(friction)}
      }}
      device [
        RotationalMotor {{
          name "{prefix}_coxa_joint"
          minPosition {_fmt(float(lim['coxa_lower']))}
          maxPosition {_fmt(float(lim['coxa_upper']))}
          maxVelocity {_fmt(vel)}
          maxTorque {_fmt(effort)}
          controlPID 10 0 0
        }}
        PositionSensor {{
          name "{prefix}_coxa_joint_sensor"
        }}
      ]
      endPoint Solid {{
        name "{prefix}_coxa_link"
        translation 0 0 0
        rotation {coxa_rot}
        children [
          Pose {{
            translation {_fmt(0.5 * l1)} 0 0
            rotation 0 1 0 {_fmt(math.pi / 2.0)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.88 0.56 0.12
                  roughness 0.45
                  metalness 0.25
                }}
                geometry Cylinder {{
                  height {_fmt(l1)}
                  radius {_fmt(coxa_r)}
                }}
              }}
            ]
          }}
          HingeJoint {{
            jointParameters HingeJointParameters {{
              axis 0 -1 0
              anchor {_fmt(l1)} 0 0
              position {_fmt(q_femur)}
              dampingConstant {_fmt(damping)}
              staticFriction {_fmt(friction)}
            }}
            device [
              RotationalMotor {{
                name "{prefix}_femur_joint"
                minPosition {_fmt(float(lim['femur_lower']))}
                maxPosition {_fmt(float(lim['femur_upper']))}
                maxVelocity {_fmt(vel)}
                maxTorque {_fmt(effort)}
                controlPID 10 0 0
              }}
              PositionSensor {{
                name "{prefix}_femur_joint_sensor"
              }}
            ]
            endPoint Solid {{
              name "{prefix}_femur_link"
              translation {_fmt(l1)} 0 0
              rotation {femur_rot}
              children [
                Pose {{
                  translation {_fmt(0.5 * l2)} 0 0
                  children [
                    Shape {{
                      appearance PBRAppearance {{
                        baseColor 0.14 0.16 0.19
                        roughness 0.5
                        metalness 0.2
                      }}
                      geometry Box {{
                        size {_fmt(l2)} {_fmt(femur_t)} {_fmt(femur_w)}
                      }}
                    }}
                  ]
                }}
                HingeJoint {{
                  jointParameters HingeJointParameters {{
                    axis 0 -1 0
                    anchor {_fmt(l2)} 0 0
                    position {_fmt(q_tibia)}
                    dampingConstant {_fmt(damping)}
                    staticFriction {_fmt(friction)}
                  }}
                  device [
                    RotationalMotor {{
                      name "{prefix}_tibia_joint"
                      minPosition {_fmt(float(lim['tibia_lower']))}
                      maxPosition {_fmt(float(lim['tibia_upper']))}
                      maxVelocity {_fmt(vel)}
                      maxTorque {_fmt(effort)}
                      controlPID 10 0 0
                    }}
                    PositionSensor {{
                      name "{prefix}_tibia_joint_sensor"
                    }}
                  ]
                  endPoint Solid {{
                    name "{prefix}_tibia_link"
                    translation {_fmt(l2)} 0 0
                    rotation {tibia_rot}
                    children [
                      Pose {{
                        translation {_fmt(0.5 * l3_shaft)} 0 0
                        rotation 0 1 0 {_fmt(math.pi / 2.0)}
                        children [
                          Shape {{
                            appearance PBRAppearance {{
                              baseColor 0.42 0.46 0.50
                              roughness 0.38
                              metalness 0.55
                            }}
                            geometry Cylinder {{
                              height {_fmt(l3_shaft)}
                              radius {_fmt(tibia_r)}
                            }}
                          }}
                        ]
                      }}
                      TouchSensor {{
                        name "{prefix}_foot_bumper"
                        translation {_fmt(l3_shaft)} 0 0
                        type "bumper"
                        contactMaterial "tpu_foot"
                        children [
                          Shape {{
                            appearance PBRAppearance {{
                              baseColor 0.08 0.08 0.09
                              roughness 0.9
                              metalness 0.0
                            }}
                            geometry Sphere {{
                              radius {_fmt(r_foot)}
                            }}
                          }}
                        ]
                        boundingObject Sphere {{
                          radius {_fmt(r_foot)}
                        }}
                      }}
                    ]
                    boundingObject Pose {{
                      translation {_fmt(0.5 * l3_shaft)} 0 0
                      rotation 0 1 0 {_fmt(math.pi / 2.0)}
                      children [
                        Cylinder {{
                          height {_fmt(l3_shaft)}
                          radius {_fmt(tibia_r)}
                        }}
                      ]
                    }}
                    physics Physics {{
                      density -1
                      mass {_fmt(tibia_m)}
                      centerOfMass [ {_fmt(0.5 * l3_shaft)} 0 0 ]
                      inertiaMatrix [ {_fmt(tibia_i[0])} {_fmt(tibia_i[1])} {_fmt(tibia_i[2])} 0 0 0 ]
                    }}
                  }}
                }}
              ]
              boundingObject Pose {{
                translation {_fmt(0.5 * l2)} 0 0
                children [
                  Box {{
                    size {_fmt(l2)} {_fmt(femur_t)} {_fmt(femur_w)}
                  }}
                ]
              }}
              physics Physics {{
                density -1
                mass {_fmt(femur_m)}
                centerOfMass [ {_fmt(0.5 * l2)} 0 0 ]
                inertiaMatrix [ {_fmt(femur_i[0])} {_fmt(femur_i[1])} {_fmt(femur_i[2])} 0 0 0 ]
              }}
            }}
          }}
        ]
        boundingObject Pose {{
          translation {_fmt(0.5 * l1)} 0 0
          rotation 0 1 0 {_fmt(math.pi / 2.0)}
          children [
            Cylinder {{
              height {_fmt(l1)}
              radius {_fmt(coxa_r)}
            }}
          ]
        }}
        physics Physics {{
          density -1
          mass {_fmt(coxa_m)}
          centerOfMass [ {_fmt(0.5 * l1)} 0 0 ]
          inertiaMatrix [ {_fmt(coxa_i[0])} {_fmt(coxa_i[1])} {_fmt(coxa_i[2])} 0 0 0 ]
        }}
      }}
    }}
  ]
}}"""


def _render_gripper_finger_vrml(
    index: int,
    roll_angle: float,
    mount_x: float,
    gripper: dict[str, Any],
) -> str:
    l_prox = float(gripper["proximal_length"])
    l_dist = float(gripper["distal_length"])
    f_w = float(gripper["finger_width"])
    f_t = float(gripper["finger_thickness"])
    r_off = float(gripper["finger_radial_offset"])
    m_prox = float(gripper["proximal_mass"])
    m_dist = float(gripper["distal_mass"])
    effort = float(gripper["effort_limit"])
    vel = float(gripper["velocity_limit"])
    p_low = float(gripper["proximal_lower"])
    p_high = float(gripper["proximal_upper"])
    mimic_m = float(gripper["distal_mimic_multiplier"])
    mimic_b = float(gripper["distal_mimic_offset"])
    d_low = p_low * mimic_m + mimic_b
    d_high = p_high * mimic_m + mimic_b

    q_prox = float(gripper["stowed_position"])
    q_dist = q_prox * mimic_m + mimic_b

    prox_i = _box_inertia_diag(m_prox, l_prox, f_w, f_t)
    dist_i = _box_inertia_diag(m_dist, l_dist, f_w * 0.9, f_t * 0.85)

    mount_rot = _axis_angle_vrml((1.0, 0.0, 0.0), roll_angle)
    prox_rot = _axis_angle_vrml((0.0, 1.0, 0.0), q_prox)
    dist_rot = _axis_angle_vrml((0.0, 1.0, 0.0), q_dist)

    return f"""Pose {{
  translation {_fmt(mount_x)} 0 0
  rotation {mount_rot}
  children [
    HingeJoint {{
      jointParameters HingeJointParameters {{
        axis 0 1 0
        anchor 0 0 {_fmt(r_off)}
        position {_fmt(q_prox)}
        dampingConstant 0.04
        staticFriction 0.01
      }}
      device [
        RotationalMotor {{
          name "gripper_finger_{index}_proximal_joint"
          minPosition {_fmt(p_low)}
          maxPosition {_fmt(p_high)}
          maxVelocity {_fmt(vel)}
          maxTorque {_fmt(effort)}
          controlPID 10 0 0
        }}
        PositionSensor {{
          name "gripper_finger_{index}_proximal_joint_sensor"
        }}
      ]
      endPoint Solid {{
        name "gripper_finger_{index}_proximal_link"
        translation 0 0 {_fmt(r_off)}
        rotation {prox_rot}
        children [
          Pose {{
            translation {_fmt(0.5 * l_prox)} 0 0
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.88 0.56 0.12
                  roughness 0.45
                  metalness 0.2
                }}
                geometry Box {{
                  size {_fmt(l_prox)} {_fmt(f_w)} {_fmt(f_t)}
                }}
              }}
            ]
          }}
          HingeJoint {{
            jointParameters HingeJointParameters {{
              axis 0 1 0
              anchor {_fmt(l_prox)} 0 0
              position {_fmt(q_dist)}
              dampingConstant 0.03
              staticFriction 0.01
            }}
            device [
              RotationalMotor {{
                name "gripper_finger_{index}_distal_joint"
                minPosition {_fmt(d_low)}
                maxPosition {_fmt(d_high)}
                maxVelocity {_fmt(vel)}
                maxTorque {_fmt(effort)}
                controlPID 10 0 0
              }}
              PositionSensor {{
                name "gripper_finger_{index}_distal_joint_sensor"
              }}
            ]
            endPoint Solid {{
              name "gripper_finger_{index}_distal_link"
              translation {_fmt(l_prox)} 0 0
              rotation {dist_rot}
              contactMaterial "tpu_finger"
              children [
                Pose {{
                  translation {_fmt(0.5 * l_dist)} 0 0
                  children [
                    Shape {{
                      appearance PBRAppearance {{
                        baseColor 0.08 0.08 0.09
                        roughness 0.9
                        metalness 0.0
                      }}
                      geometry Box {{
                        size {_fmt(l_dist)} {_fmt(f_w * 0.9)} {_fmt(f_t * 0.85)}
                      }}
                    }}
                  ]
                }}
              ]
              boundingObject Pose {{
                translation {_fmt(0.5 * l_dist)} 0 0
                children [
                  Box {{
                    size {_fmt(l_dist)} {_fmt(f_w * 0.9)} {_fmt(f_t * 0.85)}
                  }}
                ]
              }}
              physics Physics {{
                density -1
                mass {_fmt(m_dist)}
                centerOfMass [ {_fmt(0.5 * l_dist)} 0 0 ]
                inertiaMatrix [ {_fmt(dist_i[0])} {_fmt(dist_i[1])} {_fmt(dist_i[2])} 0 0 0 ]
              }}
            }}
          }}
        ]
        boundingObject Pose {{
          translation {_fmt(0.5 * l_prox)} 0 0
          children [
            Box {{
              size {_fmt(l_prox)} {_fmt(f_w)} {_fmt(f_t)}
            }}
          ]
        }}
        physics Physics {{
          density -1
          mass {_fmt(m_prox)}
          centerOfMass [ {_fmt(0.5 * l_prox)} 0 0 ]
          inertiaMatrix [ {_fmt(prox_i[0])} {_fmt(prox_i[1])} {_fmt(prox_i[2])} 0 0 0 ]
        }}
      }}
    }}
  ]
}}"""


def _render_crane_vrml(crane: dict[str, Any], gripper: dict[str, Any]) -> str:
    mount_x = float(crane["mount_x"])
    mount_y = float(crane["mount_y"])
    mount_z = float(crane["mount_z"])
    turret_h = float(crane["turret_height"])
    turret_r = float(crane["turret_radius"])
    l_boom = float(crane["l_boom"])
    l_stick = float(crane["l_stick"])
    l_wrist = float(crane["l_wrist"])
    link_w = float(crane["link_width"])
    link_t = float(crane["link_thickness"])

    m_turret = float(crane["turret_mass"])
    m_boom = float(crane["boom_mass"])
    m_stick = float(crane["stick_mass"])
    m_wrist = float(crane["wrist_mass"]) + float(gripper["palm_mass"])
    palm_r = float(gripper["palm_radius"])
    palm_l = float(gripper["palm_length"])

    effort = float(crane["servo_effort_limit"])
    vel = float(crane["servo_velocity_limit"])
    damping = float(crane["joint_damping"])
    friction = float(crane["joint_friction"])

    lim = crane["limits"]
    q_yaw = float(crane["stowed_pose"]["base_yaw"])
    q_boom = float(crane["stowed_pose"]["boom_pitch"])
    q_stick = float(crane["stowed_pose"]["stick_pitch"])
    q_wrist = float(crane["stowed_pose"]["wrist_pitch"])

    turret_i = _cylinder_inertia_diag(m_turret, turret_r, turret_h)
    boom_i = _box_inertia_diag(m_boom, l_boom, link_t, link_w)
    stick_i = _box_inertia_diag(m_stick, l_stick, link_t * 0.9, link_w * 0.9)
    wrist_i = _box_inertia_diag(m_wrist, l_wrist + palm_l, max(link_t, 2.0 * palm_r), max(link_w, 2.0 * palm_r))

    yaw_rot = _axis_angle_vrml((0.0, 0.0, 1.0), q_yaw)
    boom_rot = _axis_angle_vrml((0.0, -1.0, 0.0), q_boom)
    stick_rot = _axis_angle_vrml((0.0, -1.0, 0.0), q_stick)
    wrist_rot = _axis_angle_vrml((0.0, -1.0, 0.0), q_wrist)

    finger_blocks = [
        _render_gripper_finger_vrml(idx, roll, l_wrist + palm_l, gripper)
        for idx, roll in (
            (1, 0.0),
            (2, 2.0 * math.pi / 3.0),
            (3, 4.0 * math.pi / 3.0),
        )
    ]
    fingers_indented = "\n".join(_indent(block, 24) for block in finger_blocks)

    return f"""Pose {{
  translation {_fmt(mount_x)} {_fmt(mount_y)} {_fmt(mount_z)}
  children [
    HingeJoint {{
      jointParameters HingeJointParameters {{
        axis 0 0 1
        anchor 0 0 0
        position {_fmt(q_yaw)}
        dampingConstant {_fmt(damping)}
        staticFriction {_fmt(friction)}
      }}
      device [
        RotationalMotor {{
          name "crane_base_yaw_joint"
          minPosition {_fmt(float(lim['base_yaw_lower']))}
          maxPosition {_fmt(float(lim['base_yaw_upper']))}
          maxVelocity {_fmt(vel)}
          maxTorque {_fmt(effort)}
          controlPID 10 0 0
        }}
        PositionSensor {{
          name "crane_base_yaw_joint_sensor"
        }}
      ]
      endPoint Solid {{
        name "crane_turret_link"
        translation 0 0 0
        rotation {yaw_rot}
        children [
          Pose {{
            translation 0 0 {_fmt(0.5 * turret_h)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.88 0.56 0.12
                  roughness 0.45
                  metalness 0.25
                }}
                geometry Cylinder {{
                  height {_fmt(turret_h)}
                  radius {_fmt(turret_r)}
                }}
              }}
            ]
          }}
          HingeJoint {{
            jointParameters HingeJointParameters {{
              axis 0 -1 0
              anchor 0 0 {_fmt(turret_h)}
              position {_fmt(q_boom)}
              dampingConstant {_fmt(damping)}
              staticFriction {_fmt(friction)}
            }}
            device [
              RotationalMotor {{
                name "crane_boom_pitch_joint"
                minPosition {_fmt(float(lim['boom_pitch_lower']))}
                maxPosition {_fmt(float(lim['boom_pitch_upper']))}
                maxVelocity {_fmt(vel)}
                maxTorque {_fmt(effort)}
                controlPID 10 0 0
              }}
              PositionSensor {{
                name "crane_boom_pitch_joint_sensor"
              }}
            ]
            endPoint Solid {{
              name "crane_boom_link"
              translation 0 0 {_fmt(turret_h)}
              rotation {boom_rot}
              children [
                Pose {{
                  translation {_fmt(0.5 * l_boom)} 0 0
                  children [
                    Shape {{
                      appearance PBRAppearance {{
                        baseColor 0.88 0.56 0.12
                        roughness 0.45
                        metalness 0.25
                      }}
                      geometry Box {{
                        size {_fmt(l_boom)} {_fmt(link_t)} {_fmt(link_w)}
                      }}
                    }}
                  ]
                }}
                HingeJoint {{
                  jointParameters HingeJointParameters {{
                    axis 0 -1 0
                    anchor {_fmt(l_boom)} 0 0
                    position {_fmt(q_stick)}
                    dampingConstant {_fmt(damping)}
                    staticFriction {_fmt(friction)}
                  }}
                  device [
                    RotationalMotor {{
                      name "crane_stick_pitch_joint"
                      minPosition {_fmt(float(lim['stick_pitch_lower']))}
                      maxPosition {_fmt(float(lim['stick_pitch_upper']))}
                      maxVelocity {_fmt(vel)}
                      maxTorque {_fmt(effort)}
                      controlPID 10 0 0
                    }}
                    PositionSensor {{
                      name "crane_stick_pitch_joint_sensor"
                    }}
                  ]
                  endPoint Solid {{
                    name "crane_stick_link"
                    translation {_fmt(l_boom)} 0 0
                    rotation {stick_rot}
                    children [
                      Pose {{
                        translation {_fmt(0.5 * l_stick)} 0 0
                        children [
                          Shape {{
                            appearance PBRAppearance {{
                              baseColor 0.14 0.16 0.19
                              roughness 0.5
                              metalness 0.2
                            }}
                            geometry Box {{
                              size {_fmt(l_stick)} {_fmt(link_t * 0.9)} {_fmt(link_w * 0.9)}
                            }}
                          }}
                        ]
                      }}
                      HingeJoint {{
                        jointParameters HingeJointParameters {{
                          axis 0 -1 0
                          anchor {_fmt(l_stick)} 0 0
                          position {_fmt(q_wrist)}
                          dampingConstant {_fmt(damping)}
                          staticFriction {_fmt(friction)}
                        }}
                        device [
                          RotationalMotor {{
                            name "crane_wrist_pitch_joint"
                            minPosition {_fmt(float(lim['wrist_pitch_lower']))}
                            maxPosition {_fmt(float(lim['wrist_pitch_upper']))}
                            maxVelocity {_fmt(vel)}
                            maxTorque {_fmt(effort)}
                            controlPID 10 0 0
                          }}
                          PositionSensor {{
                            name "crane_wrist_pitch_joint_sensor"
                          }}
                        ]
                        endPoint Solid {{
                          name "crane_wrist_link"
                          translation {_fmt(l_stick)} 0 0
                          rotation {wrist_rot}
                          children [
                            Pose {{
                              translation {_fmt(0.5 * l_wrist)} 0 0
                              children [
                                Shape {{
                                  appearance PBRAppearance {{
                                    baseColor 0.42 0.46 0.50
                                    roughness 0.38
                                    metalness 0.55
                                  }}
                                  geometry Box {{
                                    size {_fmt(l_wrist)} {_fmt(link_t * 0.85)} {_fmt(link_w * 0.85)}
                                  }}
                                }}
                              ]
                            }}
                            Pose {{
                              translation {_fmt(l_wrist + 0.5 * palm_l)} 0 0
                              rotation 0 1 0 {_fmt(math.pi / 2.0)}
                              children [
                                Shape {{
                                  appearance PBRAppearance {{
                                    baseColor 0.14 0.16 0.19
                                    roughness 0.5
                                    metalness 0.2
                                  }}
                                  geometry Cylinder {{
                                    height {_fmt(palm_l)}
                                    radius {_fmt(palm_r)}
                                  }}
                                }}
                              ]
                            }}
{fingers_indented}
                          ]
                          boundingObject Group {{
                            children [
                              Pose {{
                                translation {_fmt(0.5 * l_wrist)} 0 0
                                children [
                                  Box {{
                                    size {_fmt(l_wrist)} {_fmt(link_t * 0.85)} {_fmt(link_w * 0.85)}
                                  }}
                                ]
                              }}
                              Pose {{
                                translation {_fmt(l_wrist + 0.5 * palm_l)} 0 0
                                rotation 0 1 0 {_fmt(math.pi / 2.0)}
                                children [
                                  Cylinder {{
                                    height {_fmt(palm_l)}
                                    radius {_fmt(palm_r)}
                                  }}
                                ]
                              }}
                            ]
                          }}
                          physics Physics {{
                            density -1
                            mass {_fmt(m_wrist)}
                            centerOfMass [ {_fmt(0.65 * l_wrist)} 0 0 ]
                            inertiaMatrix [ {_fmt(wrist_i[0])} {_fmt(wrist_i[1])} {_fmt(wrist_i[2])} 0 0 0 ]
                          }}
                        }}
                      }}
                    ]
                    boundingObject Pose {{
                      translation {_fmt(0.5 * l_stick)} 0 0
                      children [
                        Box {{
                          size {_fmt(l_stick)} {_fmt(link_t * 0.9)} {_fmt(link_w * 0.9)}
                        }}
                      ]
                    }}
                    physics Physics {{
                      density -1
                      mass {_fmt(m_stick)}
                      centerOfMass [ {_fmt(0.5 * l_stick)} 0 0 ]
                      inertiaMatrix [ {_fmt(stick_i[0])} {_fmt(stick_i[1])} {_fmt(stick_i[2])} 0 0 0 ]
                    }}
                  }}
                }}
              ]
              boundingObject Pose {{
                translation {_fmt(0.5 * l_boom)} 0 0
                children [
                  Box {{
                    size {_fmt(l_boom)} {_fmt(link_t)} {_fmt(link_w)}
                  }}
                ]
              }}
              physics Physics {{
                density -1
                mass {_fmt(m_boom)}
                centerOfMass [ {_fmt(0.5 * l_boom)} 0 0 ]
                inertiaMatrix [ {_fmt(boom_i[0])} {_fmt(boom_i[1])} {_fmt(boom_i[2])} 0 0 0 ]
              }}
            }}
          }}
        ]
        boundingObject Pose {{
          translation 0 0 {_fmt(0.5 * turret_h)}
          children [
            Cylinder {{
              height {_fmt(turret_h)}
              radius {_fmt(turret_r)}
            }}
          ]
        }}
        physics Physics {{
          density -1
          mass {_fmt(m_turret)}
          centerOfMass [ 0 0 {_fmt(0.5 * turret_h)} ]
          inertiaMatrix [ {_fmt(turret_i[0])} {_fmt(turret_i[1])} {_fmt(turret_i[2])} 0 0 0 ]
        }}
      }}
    }}
  ]
}}"""


def build_terra_hex_proto(dims: dict[str, Any]) -> str:
    """Generate the complete Webots R2025a `TerraHex.proto` from dimensions YAML."""
    chassis = dims["chassis"]
    cargo = dims["cargo_bay"]
    sensors = dims["sensors"]
    legs = dims["legs"]
    crane = dims["crane"]
    gripper = dims["gripper"]

    ch_l = float(chassis["length"])
    ch_w = float(chassis["width"])
    ch_h = float(chassis["height"])
    deck_t = float(chassis["deck_thickness"])
    up_z = float(chassis["upper_deck_z_local"]) - 0.5 * deck_t
    low_z = float(chassis["lower_deck_z_local"]) + 0.5 * deck_t
    stand_r = float(chassis["standoff_radius"])
    stand_h = ch_h - 2.0 * deck_t
    base_z = float(chassis["base_link_z"])

    cb_l = float(cargo["length"])
    cb_w = float(cargo["width"])
    cb_h = float(cargo["height"])
    cb_wt = float(cargo["wall_thickness"])
    cb_x = float(cargo["mount_x"])
    cb_y = float(cargo["mount_y"])
    cb_z = float(cargo["mount_z"])

    imu_cfg = sensors["imu"]
    lidar_cfg = sensors["lidar"]
    cam_cfg = sensors["camera"]
    cam_rot = _axis_angle_vrml((0.0, 1.0, 0.0), float(cam_cfg["pitch"]))

    mass_summary = compute_robot_mass_summary(dims)
    body_i = _box_inertia_diag(
        mass_summary.body_rigid_mass_kg,
        ch_l,
        ch_w,
        ch_h + 0.5 * cb_h,
    )

    leg_blocks = [
        _render_leg_vrml(prefix, legs["mounts"][prefix], legs)
        for prefix in LEG_ORDER
    ]
    legs_indented = "\n".join(_indent(block, 6) for block in leg_blocks)
    crane_indented = _indent(_render_crane_vrml(crane, gripper), 6)

    standoff_coords = (
        (ch_l * 0.35, ch_w * 0.35),
        (ch_l * 0.35, -ch_w * 0.35),
        (-ch_l * 0.35, ch_w * 0.35),
        (-ch_l * 0.35, -ch_w * 0.35),
    )
    standoffs_vrml = "\n".join(
        _indent(
            f"""Pose {{
  translation {_fmt(sx)} {_fmt(sy)} 0
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.88 0.56 0.12
        roughness 0.4
        metalness 0.3
      }}
      geometry Cylinder {{
        height {_fmt(stand_h)}
        radius {_fmt(stand_r)}
      }}
    }}
  ]
}}""",
            6,
        )
        for sx, sy in standoff_coords
    )

    return f"""#VRML_SIM R2025a utf8
# license: Apache-2.0
# Auto-generated from TERRA-HEX dimensions YAML via terra_sim_webots.proto_builder.
# Total dry mass: {mass_summary.total_robot_mass_kg:.3f} kg

PROTO TerraHex [
  field SFVec3f    translation  0 0 {_fmt(base_z)}
  field SFRotation rotation     0 0 1 0
  field SFString   name         "terra_hex"
  field SFString   controller   "<extern>"
  field MFString   controllerArgs []
  field SFBool     supervisor   FALSE
]
{{
  Robot {{
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    controllerArgs IS controllerArgs
    supervisor IS supervisor
    children [
      # Twin-deck chassis visual structure
      Pose {{
        translation 0 0 {_fmt(up_z)}
        children [
          Shape {{
            appearance PBRAppearance {{
              baseColor 0.14 0.16 0.19
              roughness 0.5
              metalness 0.2
            }}
            geometry Box {{
              size {_fmt(ch_l)} {_fmt(ch_w * 0.72)} {_fmt(deck_t)}
            }}
          }}
          Shape {{
            appearance PBRAppearance {{
              baseColor 0.14 0.16 0.19
              roughness 0.5
              metalness 0.2
            }}
            geometry Box {{
              size {_fmt(ch_l * 0.72)} {_fmt(ch_w)} {_fmt(deck_t)}
            }}
          }}
        ]
      }}
      Pose {{
        translation 0 0 {_fmt(low_z)}
        children [
          Shape {{
            appearance PBRAppearance {{
              baseColor 0.14 0.16 0.19
              roughness 0.5
              metalness 0.2
            }}
            geometry Box {{
              size {_fmt(ch_l)} {_fmt(ch_w * 0.72)} {_fmt(deck_t)}
            }}
          }}
          Shape {{
            appearance PBRAppearance {{
              baseColor 0.14 0.16 0.19
              roughness 0.5
              metalness 0.2
            }}
            geometry Box {{
              size {_fmt(ch_l * 0.72)} {_fmt(ch_w)} {_fmt(deck_t)}
            }}
          }}
        ]
      }}
      Shape {{
        appearance PBRAppearance {{
          baseColor 0.42 0.46 0.50
          roughness 0.4
          metalness 0.55
        }}
        geometry Box {{
          size {_fmt(ch_l * 0.62)} {_fmt(ch_w * 0.62)} {_fmt(stand_h)}
        }}
      }}
{standoffs_vrml}
      # Rear modular open-top cargo bay visual structure (collision walls fused into Robot boundingObject)
      Pose {{
        translation {_fmt(cb_x)} {_fmt(cb_y)} {_fmt(cb_z)}
        children [
          Pose {{
            translation 0 0 {_fmt(0.5 * cb_wt)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.32 0.40 0.26
                  roughness 0.65
                  metalness 0.05
                }}
                geometry Box {{
                  size {_fmt(cb_l)} {_fmt(cb_w)} {_fmt(cb_wt)}
                }}
              }}
            ]
          }}
          Pose {{
            translation {_fmt(0.5 * cb_l - 0.5 * cb_wt)} 0 {_fmt(0.5 * cb_h)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.32 0.40 0.26
                  roughness 0.65
                  metalness 0.05
                }}
                geometry Box {{
                  size {_fmt(cb_wt)} {_fmt(cb_w)} {_fmt(cb_h)}
                }}
              }}
            ]
          }}
          Pose {{
            translation {_fmt(-0.5 * cb_l + 0.5 * cb_wt)} 0 {_fmt(0.5 * cb_h)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.32 0.40 0.26
                  roughness 0.65
                  metalness 0.05
                }}
                geometry Box {{
                  size {_fmt(cb_wt)} {_fmt(cb_w)} {_fmt(cb_h)}
                }}
              }}
            ]
          }}
          Pose {{
            translation 0 {_fmt(0.5 * cb_w - 0.5 * cb_wt)} {_fmt(0.5 * cb_h)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.32 0.40 0.26
                  roughness 0.65
                  metalness 0.05
                }}
                geometry Box {{
                  size {_fmt(cb_l)} {_fmt(cb_wt)} {_fmt(cb_h)}
                }}
              }}
            ]
          }}
          Pose {{
            translation 0 {_fmt(-0.5 * cb_w + 0.5 * cb_wt)} {_fmt(0.5 * cb_h)}
            children [
              Shape {{
                appearance PBRAppearance {{
                  baseColor 0.32 0.40 0.26
                  roughness 0.65
                  metalness 0.05
                }}
                geometry Box {{
                  size {_fmt(cb_l)} {_fmt(cb_wt)} {_fmt(cb_h)}
                }}
              }}
            ]
          }}
        ]
      }}
      # Onboard 9-DoF IMU (BNO085) + simulation ground-truth GPS
      InertialUnit {{
        name "imu_orientation"
        translation {_fmt(float(imu_cfg['x']))} {_fmt(float(imu_cfg['y']))} {_fmt(float(imu_cfg['z']))}
      }}
      Gyro {{
        name "imu_gyro"
        translation {_fmt(float(imu_cfg['x']))} {_fmt(float(imu_cfg['y']))} {_fmt(float(imu_cfg['z']))}
      }}
      Accelerometer {{
        name "imu_accel"
        translation {_fmt(float(imu_cfg['x']))} {_fmt(float(imu_cfg['y']))} {_fmt(float(imu_cfg['z']))}
      }}
      GPS {{
        name "gps_ground_truth"
        translation 0 0 0
      }}
      # Front chin-mounted 2D LiDAR (unobstructed aft crane sweep)
      Lidar {{
        name "lidar_2d"
        translation {_fmt(float(lidar_cfg['x']))} {_fmt(float(lidar_cfg['y']))} {_fmt(float(lidar_cfg['z']))}
        horizontalResolution 360
        fieldOfView {_fmt(2.0 * math.pi)}
        verticalFieldOfView 0.05
        numberOfLayers 1
        minRange {_fmt(max(0.05, 0.35 * ch_l))}
        maxRange {_fmt(max(6.0, 50.0 * ch_l))}
        children [
          Shape {{
            appearance PBRAppearance {{
              baseColor 0.12 0.45 0.78
              roughness 0.35
              metalness 0.3
            }}
            geometry Cylinder {{
              height {_fmt(float(lidar_cfg['height']))}
              radius {_fmt(float(lidar_cfg['radius']))}
            }}
          }}
        ]
      }}
      # Front upper-deck RGB-D Camera (OAK-D Lite)
      Pose {{
        translation {_fmt(float(cam_cfg['x']))} {_fmt(float(cam_cfg['y']))} {_fmt(float(cam_cfg['z']))}
        rotation {cam_rot}
        children [
          Shape {{
            appearance PBRAppearance {{
              baseColor 0.12 0.45 0.78
              roughness 0.35
              metalness 0.3
            }}
            geometry Box {{
              size {_fmt(float(cam_cfg['length']))} {_fmt(float(cam_cfg['width']))} {_fmt(float(cam_cfg['height']))}
            }}
          }}
          Camera {{
            name "camera_rgb"
            fieldOfView 1.204
            width 320
            height 240
            near {_fmt(max(0.03, 0.15 * ch_l))}
            far {_fmt(max(6.0, 50.0 * ch_l))}
          }}
          RangeFinder {{
            name "camera_depth"
            fieldOfView 1.204
            width 320
            height 240
            minRange {_fmt(max(0.08, 0.35 * ch_l))}
            maxRange {_fmt(max(4.0, 25.0 * ch_l))}
          }}
        ]
      }}
      # 6 x 3-DoF Sprawling Insectoid Legs
{legs_indented}
      # 4-DoF Front Crane Arm + 3-Finger Adaptive Gripper
{crane_indented}
    ]
    boundingObject Group {{
      children [
        Box {{
          size {_fmt(ch_l)} {_fmt(ch_w)} {_fmt(ch_h)}
        }}
        Pose {{
          translation {_fmt(cb_x)} {_fmt(cb_y)} {_fmt(cb_z + 0.5 * cb_wt)}
          children [ Box {{ size {_fmt(cb_l)} {_fmt(cb_w)} {_fmt(cb_wt)} }} ]
        }}
        Pose {{
          translation {_fmt(cb_x + 0.5 * cb_l - 0.5 * cb_wt)} {_fmt(cb_y)} {_fmt(cb_z + 0.5 * cb_h)}
          children [ Box {{ size {_fmt(cb_wt)} {_fmt(cb_w)} {_fmt(cb_h)} }} ]
        }}
        Pose {{
          translation {_fmt(cb_x - 0.5 * cb_l + 0.5 * cb_wt)} {_fmt(cb_y)} {_fmt(cb_z + 0.5 * cb_h)}
          children [ Box {{ size {_fmt(cb_wt)} {_fmt(cb_w)} {_fmt(cb_h)} }} ]
        }}
        Pose {{
          translation {_fmt(cb_x)} {_fmt(cb_y + 0.5 * cb_w - 0.5 * cb_wt)} {_fmt(cb_z + 0.5 * cb_h)}
          children [ Box {{ size {_fmt(cb_l)} {_fmt(cb_wt)} {_fmt(cb_h)} }} ]
        }}
        Pose {{
          translation {_fmt(cb_x)} {_fmt(cb_y - 0.5 * cb_w + 0.5 * cb_wt)} {_fmt(cb_z + 0.5 * cb_h)}
          children [ Box {{ size {_fmt(cb_l)} {_fmt(cb_wt)} {_fmt(cb_h)} }} ]
        }}
      ]
    }}
    physics Physics {{
      density -1
      mass {_fmt(mass_summary.body_rigid_mass_kg)}
      centerOfMass [ {_fmt(mass_summary.body_com_xyz[0])} {_fmt(mass_summary.body_com_xyz[1])} {_fmt(mass_summary.body_com_xyz[2])} ]
      inertiaMatrix [ {_fmt(body_i[0])} {_fmt(body_i[1])} {_fmt(body_i[2])} 0 0 0 ]
    }}
  }}
}}
"""


def build_proving_ground_world(
    dims: dict[str, Any],
    sim_cfg: dict[str, Any],
    proto_rel_path: str = "../protos/TerraHex.proto",
) -> str:
    """Generate a self-contained Webots R2025a outdoor proving-ground `.wbt` world."""
    chassis = dims["chassis"]
    crane = dims["crane"]
    webots_sim = sim_cfg["webots_sim"]
    phys = sim_cfg["terrain_physics"]
    pg = sim_cfg["proving_ground"]

    ch_l = float(chassis["length"])
    ch_w = float(chassis["width"])
    clear = float(chassis["ground_clearance"])
    base_z = float(chassis["base_link_z"])
    ch_mass = float(chassis["mass"])

    basic_step = int(webots_sim["basic_time_step_ms"])
    arena = float(pg["arena_size_ratio"]) * ch_l
    half_arena = 0.5 * arena
    wall_t = 0.25 * ch_l
    wall_h = 1.6 * clear

    # 15-deg outdoor test ramp (climb + flat plateau + descent) scaled to chassis
    slope_rad = math.radians(float(pg["ramp_slope_deg"]))
    ramp_len = float(pg["ramp_length_ratio"]) * ch_l
    ramp_w = float(pg["ramp_width_ratio"]) * ch_w
    ramp_thick = 0.12 * ch_l
    ramp_h = ramp_len * math.sin(slope_rad)
    ramp_run = ramp_len * math.cos(slope_rad)
    plateau_len = 3.2 * ch_l
    ramp_x0 = 4.2 * ch_l
    ramp_y0 = 4.0 * ch_w

    # Two stepped cobble / rough-terrain test strips ahead-right
    step_ratios = [float(r) for r in pg["step_height_ratios"]]
    step_h1 = step_ratios[0] * clear
    step_h2 = step_ratios[1] * clear if len(step_ratios) > 1 else step_h1 * 1.6
    cobble_x0 = 4.0 * ch_l
    cobble_y0 = -4.2 * ch_w

    # Graspable sample props scaled to chassis & crane reach
    sample_d = float(pg["sample_diameter_ratio"]) * ch_l
    sample_r = 0.5 * sample_d
    sample_m = max(0.05, float(pg["sample_mass_ratio"]) * ch_mass)
    sample_i = (2.0 / 5.0) * sample_m * sample_r * sample_r

    # First sample placed right inside Phase A/B forward crane pick envelope
    crane_reach = float(crane["l_boom"]) + float(crane["l_stick"])
    near_sample_x = float(crane["mount_x"]) + 0.72 * crane_reach
    near_sample_y = 0.15 * ch_w

    # Camera viewpoint scaled cleanly to robot size
    vp_dist = 4.5 * ch_l
    vp_z = 2.6 * ch_l

    return f"""#VRML_SIM R2025a utf8
# TERRA-HEX Outdoor Proving Ground (scale-invariant, auto-generated)

EXTERNPROTO "{proto_rel_path}"

WorldInfo {{
  title "TERRA-HEX Outdoor Proving Ground"
  info [
    "Modular 6-legged explorer and transport robot rough-terrain proving ground."
    "Includes flat staging pad, {pg['ramp_slope_deg']} deg slope ramp, stepped cobbles, SLAM landmarks, and graspable sample props."
  ]
  basicTimeStep {basic_step}
  coordinateSystem "ENU"
  gravity 9.81
  contactProperties [
    ContactProperties {{
      material1 "tpu_foot"
      material2 "default"
      coulombFriction [ {_fmt(float(phys['tpu_foot_friction']))} ]
      bounce {_fmt(float(phys['contact_bounce']))}
      softCFM {_fmt(float(phys['contact_soft_cfm']))}
      softERP {_fmt(float(phys['contact_soft_erp']))}
    }}
    ContactProperties {{
      material1 "tpu_finger"
      material2 "sample_object"
      coulombFriction [ {_fmt(float(phys['sample_object_friction']))} ]
      bounce 0
      softCFM {_fmt(float(phys['contact_soft_cfm']))}
      softERP {_fmt(float(phys['contact_soft_erp']))}
    }}
    ContactProperties {{
      material1 "default"
      material2 "sample_object"
      coulombFriction [ {_fmt(float(phys['cargo_bay_friction']))} ]
      bounce 0
      softCFM {_fmt(float(phys['contact_soft_cfm']))}
      softERP {_fmt(float(phys['contact_soft_erp']))}
    }}
  ]
}}

Viewpoint {{
  orientation -0.22 0.28 0.93 2.35
  position {_fmt(vp_dist)} {_fmt(-0.85 * vp_dist)} {_fmt(vp_z)}
  follow "terra_hex"
  followType "Tracking Shot"
  followSmoothness 0.85
}}

Background {{
  skyColor [
    0.58 0.74 0.92
    0.80 0.87 0.95
  ]
}}

DirectionalLight {{
  ambientIntensity 0.65
  direction -0.45 0.35 -0.82
  intensity 1.4
  castShadows TRUE
}}

# Outdoor proving ground floor (compacted earth & gravel)
Solid {{
  name "proving_ground_floor"
  translation 0 0 {_fmt(-0.5 * wall_t)}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.52 0.45 0.36
        roughness 0.92
        metalness 0.0
      }}
      geometry Box {{
        size {_fmt(arena)} {_fmt(arena)} {_fmt(wall_t)}
      }}
    }}
  ]
  boundingObject Box {{
    size {_fmt(arena)} {_fmt(arena)} {_fmt(wall_t)}
  }}
}}

# Perimeter low berm walls for 2D LiDAR SLAM boundary
Solid {{
  name "perimeter_north_wall"
  translation {_fmt(half_arena)} 0 {_fmt(0.5 * wall_h)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.42 0.38 0.33 roughness 0.9 metalness 0 }}
      geometry Box {{ size {_fmt(wall_t)} {_fmt(arena)} {_fmt(wall_h)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(wall_t)} {_fmt(arena)} {_fmt(wall_h)} }}
}}
Solid {{
  name "perimeter_south_wall"
  translation {_fmt(-half_arena)} 0 {_fmt(0.5 * wall_h)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.42 0.38 0.33 roughness 0.9 metalness 0 }}
      geometry Box {{ size {_fmt(wall_t)} {_fmt(arena)} {_fmt(wall_h)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(wall_t)} {_fmt(arena)} {_fmt(wall_h)} }}
}}
Solid {{
  name "perimeter_west_wall"
  translation 0 {_fmt(half_arena)} {_fmt(0.5 * wall_h)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.42 0.38 0.33 roughness 0.9 metalness 0 }}
      geometry Box {{ size {_fmt(arena)} {_fmt(wall_t)} {_fmt(wall_h)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(arena)} {_fmt(wall_t)} {_fmt(wall_h)} }}
}}
Solid {{
  name "perimeter_east_wall"
  translation 0 {_fmt(-half_arena)} {_fmt(0.5 * wall_h)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.42 0.38 0.33 roughness 0.9 metalness 0 }}
      geometry Box {{ size {_fmt(arena)} {_fmt(wall_t)} {_fmt(wall_h)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(arena)} {_fmt(wall_t)} {_fmt(wall_h)} }}
}}

# Slope test ramp ({pg['ramp_slope_deg']} deg climb + plateau + descent)
Solid {{
  name "slope_ramp_ascent"
  translation {_fmt(ramp_x0 + 0.5 * ramp_run)} {_fmt(ramp_y0)} {_fmt(0.5 * ramp_h - 0.5 * ramp_thick * math.cos(slope_rad))}
  rotation 0 -1 0 {_fmt(slope_rad)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.58 0.48 0.35 roughness 0.88 metalness 0 }}
      geometry Box {{ size {_fmt(ramp_len)} {_fmt(ramp_w)} {_fmt(ramp_thick)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(ramp_len)} {_fmt(ramp_w)} {_fmt(ramp_thick)} }}
}}
Solid {{
  name "slope_ramp_plateau"
  translation {_fmt(ramp_x0 + ramp_run + 0.5 * plateau_len)} {_fmt(ramp_y0)} {_fmt(ramp_h - 0.5 * ramp_thick)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.55 0.46 0.34 roughness 0.88 metalness 0 }}
      geometry Box {{ size {_fmt(plateau_len)} {_fmt(ramp_w)} {_fmt(ramp_thick)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(plateau_len)} {_fmt(ramp_w)} {_fmt(ramp_thick)} }}
}}
Solid {{
  name "slope_ramp_descent"
  translation {_fmt(ramp_x0 + ramp_run + plateau_len + 0.5 * ramp_run)} {_fmt(ramp_y0)} {_fmt(0.5 * ramp_h - 0.5 * ramp_thick * math.cos(slope_rad))}
  rotation 0 1 0 {_fmt(slope_rad)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.58 0.48 0.35 roughness 0.88 metalness 0 }}
      geometry Box {{ size {_fmt(ramp_len)} {_fmt(ramp_w)} {_fmt(ramp_thick)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(ramp_len)} {_fmt(ramp_w)} {_fmt(ramp_thick)} }}
}}

# Stepped rough-terrain cobble obstacles
Solid {{
  name "rough_step_low_1"
  translation {_fmt(cobble_x0)} {_fmt(cobble_y0)} {_fmt(0.5 * step_h1)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.46 0.44 0.41 roughness 0.92 metalness 0 }}
      geometry Box {{ size {_fmt(1.2 * ch_l)} {_fmt(2.5 * ch_w)} {_fmt(step_h1)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(1.2 * ch_l)} {_fmt(2.5 * ch_w)} {_fmt(step_h1)} }}
}}
Solid {{
  name "rough_step_high_2"
  translation {_fmt(cobble_x0 + 1.5 * ch_l)} {_fmt(cobble_y0)} {_fmt(0.5 * step_h2)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.42 0.40 0.38 roughness 0.92 metalness 0 }}
      geometry Box {{ size {_fmt(1.2 * ch_l)} {_fmt(2.5 * ch_w)} {_fmt(step_h2)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(1.2 * ch_l)} {_fmt(2.5 * ch_w)} {_fmt(step_h2)} }}
}}

# SLAM landmark boulders & survey crates (non-symmetric 2D LiDAR features)
Solid {{
  name "landmark_boulder_1"
  translation {_fmt(6.0 * ch_l)} {_fmt(-1.2 * ch_l)} {_fmt(0.8 * clear)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.38 0.36 0.35 roughness 0.95 metalness 0 }}
      geometry Box {{ size {_fmt(1.4 * ch_l)} {_fmt(1.1 * ch_l)} {_fmt(1.6 * clear)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(1.4 * ch_l)} {_fmt(1.1 * ch_l)} {_fmt(1.6 * clear)} }}
}}
Solid {{
  name "landmark_crate_2"
  translation {_fmt(-4.5 * ch_l)} {_fmt(3.8 * ch_l)} {_fmt(0.9 * clear)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.62 0.45 0.24 roughness 0.8 metalness 0 }}
      geometry Box {{ size {_fmt(1.3 * ch_l)} {_fmt(1.3 * ch_l)} {_fmt(1.8 * clear)} }}
    }}
  ]
  boundingObject Box {{ size {_fmt(1.3 * ch_l)} {_fmt(1.3 * ch_l)} {_fmt(1.8 * clear)} }}
}}
Solid {{
  name "landmark_pillar_3"
  translation {_fmt(-3.5 * ch_l)} {_fmt(-4.5 * ch_l)} {_fmt(1.1 * clear)}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor 0.48 0.50 0.52 roughness 0.75 metalness 0.1 }}
      geometry Cylinder {{ height {_fmt(2.2 * clear)} radius {_fmt(0.55 * ch_l)} }}
    }}
  ]
  boundingObject Cylinder {{ height {_fmt(2.2 * clear)} radius {_fmt(0.55 * ch_l)} }}
}}

# Graspable dynamic physics sample props (near crane reach + field collection)
DEF SAMPLE_ROCK_NEAR Solid {{
  name "sample_rock_near"
  translation {_fmt(near_sample_x)} {_fmt(near_sample_y)} {_fmt(sample_r)}
  contactMaterial "sample_object"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.85 0.36 0.12
        roughness 0.75
        metalness 0.05
      }}
      geometry Sphere {{
        radius {_fmt(sample_r)}
      }}
    }}
  ]
  boundingObject Sphere {{
    radius {_fmt(sample_r)}
  }}
  physics Physics {{
    density -1
    mass {_fmt(sample_m)}
    centerOfMass [ 0 0 0 ]
    inertiaMatrix [ {_fmt(max(2.0e-5, sample_i))} {_fmt(max(2.0e-5, sample_i))} {_fmt(max(2.0e-5, sample_i))} 0 0 0 ]
  }}
}}
DEF SAMPLE_ORE_FIELD_1 Solid {{
  name "sample_ore_field_1"
  translation {_fmt(3.0 * ch_l)} {_fmt(-1.8 * ch_w)} {_fmt(sample_r)}
  contactMaterial "sample_object"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.18 0.72 0.35
        roughness 0.7
        metalness 0.1
      }}
      geometry Box {{
        size {_fmt(sample_d)} {_fmt(sample_d)} {_fmt(sample_d)}
      }}
    }}
  ]
  boundingObject Box {{
    size {_fmt(sample_d)} {_fmt(sample_d)} {_fmt(sample_d)}
  }}
  physics Physics {{
    density -1
    mass {_fmt(sample_m)}
  }}
}}
DEF SAMPLE_CORE_FIELD_2 Solid {{
  name "sample_core_field_2"
  translation {_fmt(5.5 * ch_l)} {_fmt(1.5 * ch_w)} {_fmt(sample_r)}
  contactMaterial "sample_object"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.90 0.72 0.15
        roughness 0.65
        metalness 0.1
      }}
      geometry Cylinder {{
        height {_fmt(sample_d)}
        radius {_fmt(0.85 * sample_r)}
      }}
    }}
  ]
  boundingObject Cylinder {{
    height {_fmt(sample_d)}
    radius {_fmt(0.85 * sample_r)}
  }}
  physics Physics {{
    density -1
    mass {_fmt(sample_m)}
  }}
}}

# TERRA-HEX Autonomous Explorer & Transport Hexapod
DEF TERRA_HEX TerraHex {{
  translation 0 0 {_fmt(base_z)}
  rotation 0 0 1 0
  name "terra_hex"
  controller "<extern>"
  supervisor TRUE
}}
"""


def generate_assets(
    dimensions_yaml: Path,
    sim_params_yaml: Path,
    proto_out: Path,
    world_out: Path,
) -> tuple[Path, Path]:
    """Read YAML configs and write `TerraHex.proto` and `terra_proving_ground.wbt`."""
    dims = yaml.safe_load(dimensions_yaml.read_text(encoding="utf-8"))
    sim_cfg = yaml.safe_load(sim_params_yaml.read_text(encoding="utf-8"))

    proto_text = build_terra_hex_proto(dims)
    world_text = build_proving_ground_world(dims, sim_cfg)

    proto_out.parent.mkdir(parents=True, exist_ok=True)
    world_out.parent.mkdir(parents=True, exist_ok=True)
    proto_out.write_text(proto_text, encoding="utf-8")
    world_out.write_text(world_text, encoding="utf-8")
    return proto_out, world_out


def main(argv: list[str] | None = None) -> int:
    pkg_root = Path(__file__).resolve().parents[1]
    default_dims = pkg_root.parent / "terra_description" / "config" / "dimensions_05m.yaml"
    default_sim = pkg_root / "config" / "webots_params.yaml"
    default_proto = pkg_root / "protos" / "TerraHex.proto"
    default_world = pkg_root / "worlds" / "terra_proving_ground.wbt"

    parser = argparse.ArgumentParser(
        description="Generate Webots R2025a TerraHex.proto and proving ground world from YAML."
    )
    parser.add_argument("--dimensions", type=Path, default=default_dims)
    parser.add_argument("--sim-params", type=Path, default=default_sim)
    parser.add_argument("--proto-out", type=Path, default=default_proto)
    parser.add_argument("--world-out", type=Path, default=default_world)
    args = parser.parse_args(argv)

    proto_path, world_path = generate_assets(
        args.dimensions,
        args.sim_params,
        args.proto_out,
        args.world_out,
    )
    print(f"Generated {proto_path}")
    print(f"Generated {world_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
