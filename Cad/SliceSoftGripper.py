"""Slice the soft gripper for the Kobra S1 and save projects that open in Anycubic Slicer Next, ready to print.

Run after PrepareSoftGripper.py:
  & Cad\\.venv\\Scripts\\python.exe Cad\\SliceSoftGripper.py
It writes one .3mf per plate to Aaran 3D Prints\\SO101\\Soft Gripper\\Print, settings embedded, and leaves the
slicer's own saved presets alone. The PLA job uses the PLA Gyroid, 15% preset with the upstream support rule. The TPU jobs start from
the same preset and slow it down for 90A; Anycubic only rates this printer for 95A and harder, so these numbers are
its TPU guide's, and the first print is the test.
"""
import json as Json
import os as Os
from pathlib import Path
import shutil as Shutil
import subprocess as Subprocess
import sys as Sys
import tempfile as Tempfile

SlicerExe = Path("C:/Program Files/AnycubicSlicerNext/AnycubicSlicerNext.exe")
DataRoot = Path(Os.environ["APPDATA"]) / "AnycubicSlicerNext"
SystemRoot = DataRoot / "system/Anycubic"
UserRoot = DataRoot / "user/550093"
Parts = Path.home() / "Aaran 3D Prints/SO101/Soft Gripper"
Output = Parts / "Print"
Machine = "Anycubic Kobra S1 0.4 nozzle"
BedType = "Textured PEI Plate"
PlaFilament = "ELEGOO PLA Plus @Anycubic Kobra S1 0.4 nozzle"   # the one the recent projects use
PlaProcess = "PLA Gyroid, 15%"
TpuFilament = "Anycubic TPU @Anycubic Kobra S1 0.4 nozzle"      # the base of the TPU 90A settings below

# The upstream build notes: supports everywhere, none in horizontal screw holes. Build-plate-only supports cannot reach the servo cage
# roof or the jaw's idler plate, which would sag into the space the servo needs. Upstream's 45 deg threshold fills the screw holes here;
# 10 deg leaves them clear and still holds up the flat roofs (measured from the G-code).
PlaProcessChanges = {"support_on_build_plate_only": "0", "support_threshold_angle": "10", "support_type": "normal(auto)"}
# Anycubic's S1 TPU guide: 220-230 C (220 here, the low end, oozes least), 20-30 mm/s core, 15-20 outer wall, 10-15 first layer, 0.5-1.5 mm retraction.
TpuProcessChanges = {
    # Against stringing (the first print strung badly): finish one finger before starting the other instead of hopping between them every
    # layer, keep travel inside the part so it does not cross the open cells, and travel fast. The fingers are 26 mm tall, under the
    # printer's 40 mm rod clearance, so printing one whole object at a time is allowed.
    "print_sequence": "by object", "reduce_crossing_wall": "1", "max_travel_detour_distance": "0",
    "name": "TPU 90A Gyroid, 15%", "print_settings_id": "TPU 90A Gyroid, 15%",
    "enable_support": "0",                 # the finger lies flat, its walls straight up
    "wall_generator": "arachne",           # fills the 1.8 to 2.7 mm walls without gaps
    "wall_sequence": "inner wall/outer wall",
    "outer_wall_speed": "18", "inner_wall_speed": "25", "small_perimeter_speed": "18", "sparse_infill_speed": "30",
    "internal_solid_infill_speed": "25", "top_surface_speed": "18", "gap_infill_speed": "18", "initial_layer_speed": "12",
    "initial_layer_infill_speed": "15", "travel_speed": "300", "bridge_speed": "15",
    "default_acceleration": "1500", "outer_wall_acceleration": "1000", "inner_wall_acceleration": "1500", "top_surface_acceleration": "1000",
    "sparse_infill_acceleration": "1500", "internal_solid_infill_acceleration": "1500", "initial_layer_acceleration": "500", "travel_acceleration": "3000",
}
TpuFilamentChanges = {
    "name": "TPU 90A @Anycubic Kobra S1 0.4 nozzle", "filament_settings_id": ["TPU 90A @Anycubic Kobra S1 0.4 nozzle"],
    "nozzle_temperature": ["220"], "nozzle_temperature_initial_layer": ["225"], "filament_max_volumetric_speed": ["2.5"], "filament_density": ["1.21"],
    "filament_retraction_length": ["1.5"], "filament_retraction_speed": ["30"],   # the top of Anycubic's 0.5-1.5 mm range
    "filament_z_hop": ["0"], "filament_wipe": ["1"], "filament_wipe_distance": ["2"],     # no lift on retraction: on TPU it drags strings 
    # Anycubic's own TPU bed temperature on every plate, so the job is the same whichever plate the slicer window has selected.
    "textured_plate_temp": ["35"], "textured_plate_temp_initial_layer": ["35"], "hot_plate_temp": ["35"], "hot_plate_temp_initial_layer": ["35"],
    "textured_cool_plate_temp": ["35"], "textured_cool_plate_temp_initial_layer": ["35"], "cool_plate_temp": ["35"], "cool_plate_temp_initial_layer": ["35"],
}
# The stock purge line pushes about 6.4 mm3/s and primes at 96 mm3/s, far past what 90A can take without buckling in the extruder.
TpuMachineChanges = {
    "z_hop": ["0"],
    "before_layer_change_gcode": "{if layer_num==0} ; PURGE LINE\nM204 P500\nSET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=9\nG1 Z0.50 F900 ; for object exclusion\n"
                                 "G1 X89.365 Y255 F18000\nG1 Z.25 F900\nG1 E1.4 F60\nG1 F600\nG1 X158.835 Y255 E3.72454\nG1 X158.835 Y255.45 E.0252\n"
                                 "G1 X89.365 Y255.45 E3.72454\nG1 X89.365 Y255.02 E.02305\nG1 Z0.5 F600\n{endif}",
}
Jobs = [
    {"File": "1 PLA Body And Moving Jaw.3mf", "Models": ["SoftGripperFixedJawBody.stl", "SoftGripperMovingJaw.stl"], "Filament": "Pla", "Process": "Pla"},
    {"File": "2 TPU 90A Both Fingers.3mf", "Models": ["SoftFingerFixed.stl", "SoftFingerMoving.stl"], "Filament": "Tpu", "Process": "Tpu"},
]


def FindPreset(Kind, Name):
    for Root in (UserRoot / Kind, UserRoot / Kind / "base", SystemRoot / Kind):
        File = Root / f"{Name}.json"
        if File.exists():
            return Json.loads(File.read_text(encoding="utf-8"))
    raise FileNotFoundError(f"{Kind} preset {Name}")


def Flatten(Kind, Name):
    """A preset with everything it inherits filled in: the command line does not follow inherits by itself."""
    Preset = FindPreset(Kind, Name)
    Parent = Preset.get("inherits", "")
    Full = {**Flatten(Kind, Parent), **Preset} if Parent else dict(Preset)
    Full["inherits"] = ""
    return Full


def WritePreset(Folder, Name, Preset, Kind):
    Final = {**Preset, "type": Kind, "from": "system", "is_custom_defined": "0", "instantiation": "true"}
    File = Folder / f"{Name}.json"
    File.write_text(Json.dumps(Final, indent=1), encoding="utf-8")
    return str(File)


if __name__ == "__main__":
    Output.mkdir(parents=True, exist_ok=True)
    for Old in Output.glob("*.3mf"):   # every job is rebuilt below, and a renamed job must not leave its old project behind
        Old.unlink()
    with Tempfile.TemporaryDirectory() as Scratch:
        Folder = Path(Scratch)
        Machines = {"Pla": WritePreset(Folder, "PlaMachine", Flatten("machine", Machine), "machine"),
                    "Tpu": WritePreset(Folder, "TpuMachine", {**Flatten("machine", Machine), **TpuMachineChanges}, "machine")}
        Processes = {"Pla": WritePreset(Folder, "PlaProcess", {**Flatten("process", PlaProcess), **PlaProcessChanges}, "process"),
                     "Tpu": WritePreset(Folder, "TpuProcess", {**Flatten("process", PlaProcess), **TpuProcessChanges}, "process")}
        Filaments = {"Pla": WritePreset(Folder, "PlaFilament", Flatten("filament", PlaFilament), "filament"),
                     "Tpu": WritePreset(Folder, "TpuFilament", {**Flatten("filament", TpuFilament), **TpuFilamentChanges}, "filament")}
        for Job in Jobs:
            Command = [str(SlicerExe), "--orient", "0", "--arrange", "1", "--ensure-on-bed", "--curr-bed-type", BedType,
                       "--load-settings", f"{Machines[Job['Process']]};{Processes[Job['Process']]}", "--load-filaments", Filaments[Job["Filament"]],
                       "--slice", "0", "--outputdir", str(Output), "--export-3mf", Job["File"]] + [str(Parts / Model) for Model in Job["Models"]]
            Result = Subprocess.run(Command, capture_output=True, text=True, errors="replace", timeout=500)
            Done = (Output / Job["File"]).exists()
            print(Job["File"], "exit", Result.returncode, "written" if Done else "MISSING", flush=True)
            if Result.returncode or not Done:
                print((Result.stdout + Result.stderr)[-1500:], flush=True)
                Sys.exit(1)
    for Loose in Output.glob("plate_*.gcode*"):   # the command line leaves these beside the projects; the .3mf holds the same G-code
        Loose.unlink()
