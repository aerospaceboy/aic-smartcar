
import json, os, pathlib, sys, time
destination=pathlib.Path(sys.argv[1])
root=pathlib.Path.cwd()
sys.path[:0]=[str(root),str(root/"tools")]
import run_vla as m
m.ROOT=destination
def mark(name,data):
    file=destination/(name+".tmp")
    file.write_text(json.dumps(data),encoding="utf-8")
    file.replace(destination/(name+".json"))
launch=m.launch_scene
def watched(key):
    child=launch(key)
    mark("client",{"pid":child.pid,"parent_pid":os.getpid()})
    return child
m.launch_scene=watched
static=m.SceneAPI.get_scene_static_data
def watched_static(self):
    result=static(self)
    mark("handshake",{"connected":True})
    return result
m.SceneAPI.get_scene_static_data=watched_static
base_loop=m.SceneAPI.main_loop
base_control=m.SceneAPI.set_vehicle_control
current=None
start=time.monotonic()
brake=float(sys.argv[3])
with (destination/"park-raw.jsonl").open("w", encoding="utf-8") as out:
    def recorded_loop(self):
        global current
        for msg, frames in base_loop(self):
            current=msg
            yield msg, frames
    def parked_only(self, control, vla_extension=None):
        if current is None or control.gear is not m.GearMode.PARKING or control.throttle != 0 or vla_extension is not None:
            raise RuntimeError("Only stationary capture may send controls")
        control=control.model_copy(update={"brake":brake})
        pose,host,status=current.pose_gnss,current.main_vehicle,current.scene_status
        row={"sdk_t":status.used_time,"wall_s":time.monotonic()-start,"sub_scene":status.sub_scene_name,
             "pose_gnss":pose.model_dump(),"speed":host.speed,"gear":host.gear.name,
             "pedal_feedback":[host.throttle,host.brake],"sent_pedals":[0.0,brake]}
        out.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+"\n")
        out.flush()
        return base_control(self,control,vla_extension=None)
    m.SceneAPI.main_loop=recorded_loop
    m.SceneAPI.set_vehicle_control=parked_only
    sys.argv=["run_vla.py",*json.loads(sys.argv[2])]
    raise SystemExit(m.main())
