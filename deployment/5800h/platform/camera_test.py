import sys, time, statistics
from capture_c import bind, close, ptr, integer, c, with_camera
version=bind("get_api_version",integer)()
ctx=bind("create_context",ptr,integer)(version)
devices=bind("query_devices",ptr,ptr)(ctx)
count=bind("get_device_count",integer,ptr)(devices)
print("sdk",version,"devices",count,flush=True)
assert count==1
device=bind("create_device",ptr,ptr,integer)(devices,0)
info=bind("get_device_info",c.c_char_p,ptr,integer)
print("camera",info(device,0),info(device,1),info(device,2),flush=True)
close("delete_device",device)
close("delete_device_list",devices)
close("delete_context",ctx)
def test(pipe):
    wait=bind("pipeline_wait_for_frames",ptr,ptr,integer)
    get=bind("extract_frame",ptr,ptr,integer)
    number=bind("get_frame_number",c.c_ulonglong,ptr)
    size=bind("get_frame_data_size",integer,ptr)
    stamp=bind("get_frame_timestamp",c.c_double,ptr)
    data=bind("get_frame_data",ptr,ptr)
    nums=[]; times=[]; valid=[]
    for i in range(int(sys.argv[1])+10):
        frames=wait(pipe,3000)
        try:
            f=get(frames,0)
            try:
                assert size(f)==848*480*2
                if i>=10:
                    nums.append(number(f))
                    times.append(stamp(f))
                    pixels=c.cast(data(f),c.POINTER(c.c_uint16))
                    valid.append(sum(pixels[j]>0 for j in range(0,848*480,397)))
            finally: close("release_frame",f)
        finally: close("release_frame",frames)
    gaps=[b-a for a,b in zip(times,times[1:])]
    print("frames",len(nums),"fps",1000*len(gaps)/sum(gaps),"missing",nums[-1]-nums[0]-len(gaps),"max_gap_ms",max(gaps),"valid_samples_median",statistics.median(valid))
    assert min(gaps)>0 and max(valid)>0
if len(sys.argv)>1: with_camera(test)
