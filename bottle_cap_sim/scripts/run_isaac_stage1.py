#!/usr/bin/env python3
"""Isaac Sim stage-1 smoke test for the LinkerHand bottle-cap task.

Run this with Isaac Sim's Python, not the system Python.

Examples:
    ./python.sh /data/projects/dexterous-hand/bottle_cap_sim/scripts/run_isaac_stage1.py
    isaacsim --python /data/projects/dexterous-hand/bottle_cap_sim/scripts/run_isaac_stage1.py
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import traceback


def _default_experience(repo_root: Path, headless: bool) -> Path | None:
    minimal = repo_root / "bottle_cap_sim/apps/stage1_minimal.kit"
    return minimal if minimal.exists() else None


def _start_simulation_app(headless: bool, experience: Path | None):
    print(f"[stage1] starting SimulationApp headless={headless} experience={experience}", flush=True)
    try:
        from isaacsim import SimulationApp
    except Exception as exc:
        raise RuntimeError(
            "Could not import isaacsim.SimulationApp. Run this script with Isaac Sim's "
            "Python environment, for example ./python.sh or isaacsim --python."
        ) from exc
    launch_config = {
        "headless": headless,
        "create_new_stage": False,
        "extra_args": [
            "--/renderer/startupMessageDisplayed=true",
            "--/persistent/renderer/startupMessageDisplayed=true",
        ],
    }
    if not headless:
        launch_config["extra_args"].extend(
            [
                "--/renderer/multiGpu/enabled=false",
                "--/renderer/gpuEnumeration/glInterop/enabled=true",
            ]
        )
    if experience is None:
        app = SimulationApp(launch_config)
    else:
        app = SimulationApp(launch_config, experience=str(experience))
    print("[stage1] SimulationApp ready", flush=True)
    return app


def _disable_viewport_mouse_wheel() -> None:
    """Avoid a minimal-experience viewport import error when scrolling."""
    try:
        import omni.kit.viewport.window.events as viewport_events
    except Exception as exc:
        print(f"[stage1] could not access viewport events: {exc}", flush=True)
        return

    disabled = 0
    for delegate in list(getattr(viewport_events, "_ui_delegate_list", [])):
        scene_view = getattr(delegate, "scene_view", None)
        if scene_view is None:
            continue
        try:
            scene_view.set_mouse_wheel_fn(None)
            disabled += 1
        except Exception:
            traceback.print_exc()

    print(f"[stage1] disabled viewport mouse wheel callbacks: {disabled}", flush=True)


def _clean_gui_layout(simulation_app, updates: int = 2) -> None:
    """Hide editor panels that can cover the lightweight Stage-1 viewport."""
    try:
        import omni.ui as ui
    except Exception as exc:
        print(f"[stage1] could not access omni.ui for GUI layout cleanup: {exc}", flush=True)
        return

    hidden = []
    for window_name in (
        "Content",
        "Property",
        "Layer",
        "Layers",
        "Stage",
        "Console",
        "Extensions",
        "Preferences",
        "Simulation Data Visualizer",
    ):
        window = ui.Workspace.get_window(window_name)
        if window is not None and getattr(window, "visible", False):
            window.visible = False
            hidden.append(window_name)

    viewport = ui.Workspace.get_window("Viewport")
    if viewport is not None:
        viewport.visible = True
        try:
            viewport.focus()
        except Exception:
            pass

    for _ in range(updates):
        simulation_app.update()

    if hidden:
        print(f"[stage1] hid GUI panels: {', '.join(hidden)}", flush=True)


def _enable_delayed_gui_renderer(simulation_app, renderer: str) -> None:
    """Enable a viewport renderer after the physics scene has been created."""
    if renderer == "none":
        return

    try:
        import carb
        import omni.kit.app
        from omni.kit.viewport.utility import get_active_viewport
    except Exception as exc:
        print(f"[stage1] could not import renderer helpers: {exc}", flush=True)
        return

    settings = carb.settings.get_settings()
    settings.set("/renderer/enabled", renderer)
    settings.set("/renderer/active", renderer)

    ext_name = f"omni.hydra.{renderer}"
    print(f"[stage1] enabling delayed GUI renderer: {renderer}", flush=True)
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled(ext_name):
        manager.set_extension_enabled_immediate(ext_name, True)

    for _ in range(3):
        simulation_app.update()

    viewport = get_active_viewport()
    if viewport is not None:
        try:
            if callable(getattr(viewport, "set_hd_engine", None)):
                viewport.set_hd_engine(renderer)
            else:
                setattr(viewport, "hydra_engine", renderer)
            print(f"[stage1] viewport hydra_engine={getattr(viewport, 'hydra_engine', None)}", flush=True)
        except Exception as exc:
            print(f"[stage1] could not assign viewport renderer {renderer}: {exc}", flush=True)

    for _ in range(10):
        simulation_app.update()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="Path to /data/projects/dexterous-hand.",
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, default=240)
    parser.add_argument(
        "--keep-open",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Keep the GUI open after the scripted run. Defaults to true in GUI mode.",
    )
    parser.add_argument("--save-usd", type=Path, default=None)
    parser.add_argument("--wrist-joint", default="AR5_5_07L_W4C4A2_joint_7")
    parser.add_argument("--max-wrist-target", type=float, default=0.8)
    parser.add_argument(
        "--control-mode",
        choices=("scripted", "static"),
        default="static",
        help="scripted applies the close-and-twist action; static leaves the hand still as a physics baseline.",
    )
    parser.add_argument(
        "--placement",
        choices=("table", "hand"),
        default="table",
        help="Automatic bottle placement mode when --bottle-position is not provided.",
    )
    parser.add_argument(
        "--bottle-position",
        type=float,
        nargs=3,
        default=None,
        metavar=("X", "Y", "Z"),
        help="Manual bottle reference position. Overrides --placement.",
    )
    parser.add_argument(
        "--palm-offset",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.105),
        metavar=("X", "Y", "Z"),
        help="Local lh_hand_base_link offset used for auto bottle placement.",
    )
    parser.add_argument(
        "--experience",
        type=Path,
        default=None,
        help="Optional Isaac Sim .kit experience. Defaults to isaacsim.exp.base.kit when available.",
    )
    parser.add_argument(
        "--disable-gui-wheel",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Disable viewport mouse-wheel zoom in GUI mode to avoid minimal-experience camera manipulator errors.",
    )
    parser.add_argument(
        "--clean-gui-layout",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Hide Content/Property/etc. panels in GUI mode so the viewport stays visible.",
    )
    parser.add_argument(
        "--gui-renderer",
        choices=("none", "rtx", "pxr"),
        default="none",
        help="Renderer to enable after the scene is built. Use rtx/pxr only for GUI visualization.",
    )
    parser.add_argument(
        "--cap-model",
        choices=("threaded", "revolute"),
        default="threaded",
        help="threaded couples cap rotation to axial lift; revolute keeps the original simple hinge approximation.",
    )
    parser.add_argument(
        "--thread-pitch",
        type=float,
        default=0.0025,
        help="Thread axial lift per full cap revolution in meters.",
    )
    parser.add_argument(
        "--max-cap-turns",
        type=float,
        default=2.0,
        help="Number of cap revolutions required to consider the cap opened.",
    )
    parser.add_argument(
        "--opening-friction",
        type=float,
        default=0.002,
        help="Constant threaded-cap resistance in radians for --opening-resistance-model constant.",
    )
    parser.add_argument(
        "--opening-resistance-model",
        choices=("constant", "realistic"),
        default="realistic",
        help=(
            "Cap opening resistance model. constant subtracts a fixed angle increment; "
            "realistic uses a data-calibrated equivalent torque curve."
        ),
    )
    parser.add_argument(
        "--seal-breakaway-torque",
        type=float,
        default=0.82,
        help="Initial cap seal/static breakaway torque in N*m for realistic resistance.",
    )
    parser.add_argument(
        "--seal-decay-turns",
        type=float,
        default=0.22,
        help="Number of cap turns over which seal/static breakaway torque decays.",
    )
    parser.add_argument(
        "--thread-friction-torque",
        type=float,
        default=0.18,
        help="Baseline screw-thread sliding torque in N*m for realistic resistance.",
    )
    parser.add_argument(
        "--viscous-torque-coeff",
        type=float,
        default=0.15,
        help="Velocity-proportional equivalent torque coefficient in N*m per desired cap radian/step.",
    )
    parser.add_argument(
        "--thread-drive-scale",
        type=float,
        default=8.0,
        help="Scale from commanded wrist yaw change to analytic cap rotation in threaded mode.",
    )
    parser.add_argument(
        "--drive-torque-scale",
        type=float,
        default=5.0,
        help="Equivalent wrist-to-cap drive torque in N*m per desired cap radian/step.",
    )
    parser.add_argument(
        "--slip-distance-threshold",
        type=float,
        default=0.06,
        help="Hand-to-cap distance above this value is reported as slip when hand placement is active.",
    )
    parser.add_argument(
        "--tilt-threshold",
        type=float,
        default=0.35,
        help="Cap tilt angle in radians above this value is reported as a tilt failure.",
    )
    parser.add_argument(
        "--corotation-threshold",
        type=float,
        default=0.25,
        help="Bottle yaw change in radians above this value is reported as bottle co-rotation.",
    )
    args = parser.parse_args()

    def opening_resistance_components(cap_angle: float, raw_increment: float) -> dict[str, float]:
        if args.opening_resistance_model == "constant":
            return {
                "seal": 0.0,
                "thread": float(args.opening_friction),
                "viscous": 0.0,
                "total": float(args.opening_friction),
                "drive": 0.0,
                "drive_ratio": 1.0,
                "unit": "rad",
            }
        turns = max(0.0, cap_angle / (2.0 * 3.141592653589793))
        decay_turns = max(float(args.seal_decay_turns), 1e-6)
        seal = float(args.seal_breakaway_torque) * float(np.exp(-turns / decay_turns))
        thread = float(args.thread_friction_torque)
        viscous = float(args.viscous_torque_coeff) * max(0.0, raw_increment)
        drive = float(args.drive_torque_scale) * max(0.0, raw_increment)
        total = seal + thread + viscous
        drive_ratio = 0.0 if drive <= 1e-9 else max(0.0, (drive - total) / drive)
        return {
            "seal": seal,
            "thread": thread,
            "viscous": viscous,
            "total": total,
            "drive": drive,
            "drive_ratio": drive_ratio,
            "unit": "Nm",
        }

    repo_root = args.repo_root.resolve()
    sys.path.insert(0, str(repo_root / "bottle_cap_sim"))

    experience = args.experience
    if experience is None:
        experience = _default_experience(repo_root, args.headless)
    keep_open = not args.headless if args.keep_open is None else args.keep_open

    simulation_app = _start_simulation_app(args.headless, experience)
    camera_eye = None
    camera_target = None
    if not args.headless and args.disable_gui_wheel:
        _disable_viewport_mouse_wheel()
    if not args.headless and args.clean_gui_layout:
        _clean_gui_layout(simulation_app)

    try:
        print("[stage1] importing numpy", flush=True)
        import numpy as np
        print("[stage1] importing omni.usd", flush=True)
        import omni.usd
        print("[stage1] importing pxr.UsdGeom", flush=True)
        from pxr import Gf, UsdGeom
        print("[stage1] importing bottle_cap_sim.isaac_stage helpers", flush=True)
        from bottle_cap_sim.isaac_stage import (
            apply_joint_targets,
            build_left_hand_mapper,
            build_scripted_close_twist_action,
            compute_bottle_position_near_left_palm,
            compute_bottle_position_on_table,
            create_bottle_cap_scene,
            create_default_lights,
            get_core_api,
            get_prim_world_position,
            import_workstation_urdf,
            set_prim_world_translation,
            WATER_BOTTLE_570ML_CAP_HEIGHT_M,
            yaw_from_world_transform,
        )

        print("[stage1] creating USD stage", flush=True)
        omni.usd.get_context().new_stage()
        print("[stage1] loading Isaac core API", flush=True)
        World, Articulation, ArticulationAction = get_core_api()
        print("[stage1] creating World", flush=True)
        world = World(stage_units_in_meters=1.0)
        print("[stage1] adding ground plane", flush=True)
        world.scene.add_default_ground_plane()

        urdf_path = repo_root / "AR5_L25_workstation_urdf/urdf/AR5_L25_workstation.urdf"
        print("[stage1] building hand action mapper", flush=True)
        mapper = build_left_hand_mapper(urdf_path)

        print(f"[stage1] importing URDF: {urdf_path}", flush=True)
        robot_prim_path = import_workstation_urdf(urdf_path, fix_base=True)
        print(f"[stage1] robot articulation: {robot_prim_path}", flush=True)

        print("[stage1] adding articulation to scene", flush=True)
        robot = world.scene.add(Articulation(prim_path=robot_prim_path, name="ar5_l25_workstation"))
        print("[stage1] resetting world", flush=True)
        world.reset()
        stage = omni.usd.get_context().get_stage()

        placement = None
        if args.bottle_position is None:
            if args.placement == "table":
                bottle_position, placement = compute_bottle_position_on_table(stage, urdf_path=urdf_path)
                table_center = placement["table_center"]
                print(
                    "[stage1] table-center bottle placement "
                    f"table_path={placement['table_path']} "
                    f"mesh_path={placement['mesh_path']} "
                    f"center=({table_center[0]:.3f}, {table_center[1]:.3f}) "
                    f"top_z={placement['table_top_z']:.3f} "
                    f"bottle_reference=({bottle_position[0]:.3f}, "
                    f"{bottle_position[1]:.3f}, {bottle_position[2]:.3f})",
                    flush=True,
                )
            else:
                bottle_position, placement = compute_bottle_position_near_left_palm(
                    stage, palm_local_offset=tuple(args.palm_offset)
                )
                hand_pos = placement["hand_position"]
                target_cap = placement["target_cap_center"]
                print(
                    "[stage1] hand-near bottle placement "
                    f"hand_path={placement['hand_path']} "
                    f"hand_pos=({hand_pos[0]:.3f}, {hand_pos[1]:.3f}, {hand_pos[2]:.3f}) "
                    f"target_cap_center=({target_cap[0]:.3f}, "
                    f"{target_cap[1]:.3f}, {target_cap[2]:.3f})",
                    flush=True,
                )
        else:
            bottle_position = tuple(args.bottle_position)
            print(
                f"[stage1] manual bottle placement position="
                f"({bottle_position[0]:.3f}, {bottle_position[1]:.3f}, {bottle_position[2]:.3f})",
                flush=True,
            )

        print("[stage1] creating bottle/cap scene", flush=True)
        create_bottle_cap_scene(position=bottle_position)
        create_default_lights()
        print("[stage1] resetting world with bottle/cap", flush=True)
        world.reset()

        if not args.headless:
            _enable_delayed_gui_renderer(simulation_app, args.gui_renderer)

            from isaacsim.core.utils.viewports import set_camera_view

            bbox_cache = UsdGeom.BBoxCache(
                0,
                [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
                useExtentsHint=True,
            )
            bounds = []
            workstation_path = str(stage.GetPrimAtPath(robot_prim_path).GetParent().GetPath())
            camera_paths = (workstation_path, "/World/Bottle")
            for prim_path in camera_paths:
                prim = stage.GetPrimAtPath(prim_path)
                if prim.IsValid():
                    bounds.append(bbox_cache.ComputeWorldBound(prim).ComputeAlignedRange())
            if bounds:
                minimum = np.array(bounds[0].GetMin(), dtype=np.float64)
                maximum = np.array(bounds[0].GetMax(), dtype=np.float64)
                for bound in bounds[1:]:
                    minimum = np.minimum(minimum, np.array(bound.GetMin(), dtype=np.float64))
                    maximum = np.maximum(maximum, np.array(bound.GetMax(), dtype=np.float64))
                center = 0.5 * (minimum + maximum)
                radius = max(float(np.linalg.norm(maximum - minimum)), 1.0)
                eye = center + radius * np.array([0.85, -1.15, 0.65], dtype=np.float64)
                camera_eye = eye
                camera_target = center
                set_camera_view(eye=eye, target=center)
                print(
                    "[stage1] GUI camera "
                    f"eye=({eye[0]:.3f}, {eye[1]:.3f}, {eye[2]:.3f}) "
                    f"target=({center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f})",
                    flush=True,
                )
                for _ in range(10):
                    simulation_app.update()
                if args.clean_gui_layout:
                    _clean_gui_layout(simulation_app)

        action = build_scripted_close_twist_action()
        targets, wrist_yaw_delta = mapper.map_action(action)
        print(f"[stage1] active hand joints: {len(mapper.active_joint_names)}", flush=True)
        print(f"[stage1] scripted wrist_yaw_delta: {wrist_yaw_delta:.4f} rad/step", flush=True)
        print(f"[stage1] control_mode: {args.control_mode}", flush=True)
        driven_joint_names = mapper.active_joint_names + (args.wrist_joint,)

        cap_path = "/World/Bottle/cap"
        bottle_body_path = "/World/Bottle/body"
        cap_xform = UsdGeom.Xformable(stage.GetPrimAtPath(cap_path))
        bottle_body_xform = UsdGeom.Xformable(stage.GetPrimAtPath(bottle_body_path))
        hand_path = placement.get("hand_path") if placement is not None else None
        initial_cap_angle = yaw_from_world_transform(cap_xform.ComputeLocalToWorldTransform(0))
        initial_bottle_yaw = yaw_from_world_transform(bottle_body_xform.ComputeLocalToWorldTransform(0))
        previous_report_angle = initial_cap_angle
        unwrapped_cap_angle = initial_cap_angle
        cap_base_position = (
            float(bottle_position[0]),
            float(bottle_position[1]),
            float(bottle_position[2] + WATER_BOTTLE_570ML_CAP_HEIGHT_M * 0.5),
        )
        threaded_cap_angle = 0.0
        cap_lift = 0.0
        resistance = {"seal": 0.0, "thread": 0.0, "viscous": 0.0, "total": 0.0}
        max_cap_lift = float(args.thread_pitch * args.max_cap_turns)
        previous_wrist_target = 0.0
        print(
            "[stage1] cap_model "
            f"mode={args.cap_model} pitch={args.thread_pitch:.4f}m/rev "
            f"max_turns={args.max_cap_turns:.2f} max_lift={max_cap_lift:.4f}m "
            f"resistance_model={args.opening_resistance_model} "
            f"opening_friction={args.opening_friction:.4f}rad "
            f"seal_breakaway_torque={args.seal_breakaway_torque:.3f}Nm "
            f"seal_decay_turns={args.seal_decay_turns:.3f} "
            f"thread_friction_torque={args.thread_friction_torque:.3f}Nm "
            f"viscous_torque_coeff={args.viscous_torque_coeff:.3f} "
            f"drive_scale={args.thread_drive_scale:.2f} "
            f"drive_torque_scale={args.drive_torque_scale:.2f}Nm/rad "
            f"slip_dist_thresh={args.slip_distance_threshold:.3f}m "
            f"tilt_thresh={args.tilt_threshold:.3f}rad "
            f"corotation_thresh={args.corotation_threshold:.3f}rad",
            flush=True,
        )

        for step in range(args.steps):
            if args.control_mode == "scripted":
                wrist_target = float(np.clip(step * wrist_yaw_delta, -args.max_wrist_target, args.max_wrist_target))
                driven_targets = {**targets, args.wrist_joint: wrist_target}
                apply_joint_targets(robot, ArticulationAction, driven_joint_names, driven_targets)
            else:
                wrist_target = 0.0
            world.step(render=not args.headless)

            if args.cap_model == "threaded":
                wrist_increment = max(0.0, wrist_target - previous_wrist_target)
                raw_cap_increment = wrist_increment * args.thread_drive_scale
                resistance = opening_resistance_components(threaded_cap_angle, raw_cap_increment)
                if args.opening_resistance_model == "constant":
                    effective_cap_increment = max(0.0, raw_cap_increment - resistance["total"])
                else:
                    effective_cap_increment = raw_cap_increment * resistance["drive_ratio"]
                threaded_cap_angle = min(threaded_cap_angle + effective_cap_increment, args.max_cap_turns * 2.0 * np.pi)
                cap_lift = min(threaded_cap_angle / (2.0 * np.pi) * args.thread_pitch, max_cap_lift)
                set_prim_world_translation(
                    stage,
                    cap_path,
                    (cap_base_position[0], cap_base_position[1], cap_base_position[2] + cap_lift),
                )
                previous_wrist_target = wrist_target

            if step % 30 == 0:
                transform = cap_xform.ComputeLocalToWorldTransform(0)
                pos = transform.ExtractTranslation()
                if args.cap_model == "threaded":
                    cap_angle = float(threaded_cap_angle)
                    cap_delta = float(threaded_cap_angle)
                else:
                    cap_angle = yaw_from_world_transform(transform)
                    cap_increment = float(
                        np.arctan2(np.sin(cap_angle - previous_report_angle), np.cos(cap_angle - previous_report_angle))
                    )
                    unwrapped_cap_angle += cap_increment
                    cap_delta = float(unwrapped_cap_angle - initial_cap_angle)
                    cap_lift = 0.0
                    previous_report_angle = cap_angle
                cap_turns = float(cap_delta / (2.0 * np.pi))
                cap_opened = bool(cap_lift >= max_cap_lift - 1e-6)
                cap_up = transform.TransformDir(Gf.Vec3d(0.0, 0.0, 1.0))
                cap_up_vec = np.array([cap_up[0], cap_up[1], cap_up[2]], dtype=np.float64)
                cap_up_norm = max(float(np.linalg.norm(cap_up_vec)), 1e-9)
                cap_tilt = float(np.arccos(np.clip(cap_up_vec[2] / cap_up_norm, -1.0, 1.0)))
                bottle_yaw = yaw_from_world_transform(bottle_body_xform.ComputeLocalToWorldTransform(0))
                bottle_corotation = float(
                    abs(np.arctan2(np.sin(bottle_yaw - initial_bottle_yaw), np.cos(bottle_yaw - initial_bottle_yaw)))
                )
                if hand_path is None:
                    hand_cap_dist = float("nan")
                    slipped = False
                else:
                    hand_pos = get_prim_world_position(stage, hand_path)
                    hand_cap_dist = float(
                        np.linalg.norm(
                            np.array([pos[0], pos[1], pos[2]], dtype=np.float64)
                            - np.array(hand_pos, dtype=np.float64)
                        )
                    )
                    slipped = bool(hand_cap_dist > args.slip_distance_threshold and step > 10)
                tilted = bool(cap_tilt > args.tilt_threshold)
                corotated = bool(bottle_corotation > args.corotation_threshold)
                print(
                    f"[stage1] step={step:04d} wrist={wrist_target:.3f} "
                    f"cap_pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) "
                    f"cap_angle={cap_angle:.3f} cap_delta={cap_delta:.3f} "
                    f"cap_turns={cap_turns:.3f} cap_lift={cap_lift:.4f} "
                    f"cap_opened={cap_opened} "
                    f"opening_resistance={resistance['total']:.4f}{resistance.get('unit', '')} "
                    f"drive_torque={resistance.get('drive', 0.0):.4f}Nm "
                    f"drive_ratio={resistance.get('drive_ratio', 1.0):.3f} "
                    f"seal_resistance={resistance['seal']:.4f} "
                    f"thread_resistance={resistance['thread']:.4f} "
                    f"viscous_resistance={resistance['viscous']:.4f} "
                    f"hand_cap_dist={hand_cap_dist:.3f} slipped={slipped} "
                    f"cap_tilt={cap_tilt:.3f} tilted={tilted} "
                    f"bottle_corotation={bottle_corotation:.3f} corotated={corotated}",
                    flush=True,
                )

        if args.save_usd is not None:
            args.save_usd.parent.mkdir(parents=True, exist_ok=True)
            omni.usd.get_context().save_as_stage(str(args.save_usd))
            print(f"[stage1] saved stage: {args.save_usd}", flush=True)

        print("[stage1] completed Isaac smoke run", flush=True)
        if keep_open:
            world.pause()
            print("[stage1] GUI paused; close the Isaac Sim window to exit", flush=True)
            while simulation_app.is_running():
                simulation_app.update()
    except BaseException as exc:
        print(f"[stage1] fatal {type(exc).__name__}: {exc!r}", flush=True)
        traceback.print_exc()
        raise
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()
