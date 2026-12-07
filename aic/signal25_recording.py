"""Ordered, local SDK evidence recording outside the steering and pedal callback."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from types import SimpleNamespace

import cv2


class JunctionRecording:
    def __init__(self,directory):
        self.directory = directory
        self.images = directory/"camera"
        self.images.mkdir()
        self.pool = ThreadPoolExecutor(max_workers=1,thread_name_prefix="signal25-evidence")
        self.jobs = []
        self.timeline = (directory/"decisions.jsonl").open("a",encoding="utf-8",buffering=1)
        self.index = (self.images/"images.jsonl").open("a",encoding="utf-8",buffering=1)
        self.frame_id = 0

    def submit(self,diag,msg,st,frames,context,sample,photo):
        # The next SDK message is a new model. Own all pixel buffers before
        # returning to the streaming decoder, including the small placeholder frames.
        owned = [SimpleNamespace(id=f.id,frame=f.frame.copy() if f.frame is not None else None) for f in frames]
        while self.jobs and self.jobs[0].done():
            self.jobs.pop(0).result()
        self.jobs.append(self.pool.submit(self._write,self.frame_id,diag,msg,st,owned,context,sample,photo))
        self.frame_id += 1

    def _write(self,index,diag,msg,st,frames,context,sample,photo):
        cams = {c.id:c for c in msg.sensor.ego_rgb_cams}
        for number,f in enumerate(frames):
            cam,im = cams.get(f.id),f.frame
            if cam is None or im is None or im.shape[:2]!=(cam.image_height,cam.image_width):
                continue
            encoded,data = cv2.imencode(".png",im,[cv2.IMWRITE_PNG_COMPRESSION,1])
            if not encoded:
                raise IOError("Cannot archive the complete SDK camera image")
            name = f"{index:06d}-{number}.png"
            (self.images/name).write_bytes(data.tobytes())
            self.index.write(json.dumps(dict(frame=index,t=st.sim_t,camera=f.id,file=name))+"\n")
            if photo:
                sample["image"] = (Path("camera")/name).as_posix()
        self.timeline.write(json.dumps(sample,allow_nan=False)+"\n")
        if diag is not None:
            diag.observe(msg,st,frames,context)

    def close(self):
        self.pool.shutdown(wait=True)
        try:
            for job in self.jobs:
                job.result()
        finally:
            self.timeline.close()
            self.index.close()

