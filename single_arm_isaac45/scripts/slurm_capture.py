"""Four one-GPU Slurm array workers. Check Vulkan isolation before starting Kit."""
import ctypes as c, os, json, sys, subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
if not os.environ.get('SLURM_JOB_ID') or not os.environ.get('SLURM_ARRAY_TASK_ID'):raise RuntimeError('Submit capture.sbatch with sbatch')
rank=int(os.environ['SLURM_ARRAY_TASK_ID'])
if rank not in range(4):raise RuntimeError('Expected array 0-3')
# CUDA_VISIBLE_DEVICES does not by itself isolate Vulkan. Inspect actual renderer devices.
class InstanceInfo(c.Structure):
    _fields_=[('sType',c.c_uint32),('pNext',c.c_void_p),('flags',c.c_uint32),('app',c.c_void_p),('layerCount',c.c_uint32),('layers',c.c_void_p),('extCount',c.c_uint32),('exts',c.c_void_p)]
v=c.CDLL('libvulkan.so.1');instance=c.c_void_p()
v.vkCreateInstance.argtypes=[c.POINTER(InstanceInfo),c.c_void_p,c.POINTER(c.c_void_p)]
v.vkEnumeratePhysicalDevices.argtypes=[c.c_void_p,c.POINTER(c.c_uint32),c.POINTER(c.c_void_p)]
v.vkGetPhysicalDeviceProperties.argtypes=[c.c_void_p,c.c_void_p]
v.vkDestroyInstance.argtypes=[c.c_void_p,c.c_void_p]
if v.vkCreateInstance(c.byref(InstanceInfo(sType=1)),None,c.byref(instance))!=0:raise RuntimeError('Vulkan initialization failed')
try:
    count=c.c_uint32();assert v.vkEnumeratePhysicalDevices(instance,c.byref(count),None)==0
    devices=(c.c_void_p*count.value)();assert v.vkEnumeratePhysicalDevices(instance,c.byref(count),devices)==0
    nvidia=[]
    for dev in devices:
        buf=c.create_string_buffer(4096);v.vkGetPhysicalDeviceProperties(dev,buf)
        if int.from_bytes(buf.raw[8:12],'little')==0x10de:nvidia.append(buf.raw[20:276].split(b'\0')[0].decode())
finally:v.vkDestroyInstance(instance,None)
if len(nvidia)!=1:raise RuntimeError(f'Slurm task sees {len(nvidia)} NVIDIA Vulkan devices. Ask cluster admin to isolate the allocated GPU for Vulkan (device cgroup/container). CUDA masking alone is insufficient.')
output=Path(os.environ['OUTPUT_ROOT']).expanduser().resolve();output.mkdir(parents=True,exist_ok=True)
evidence={k:os.environ.get(k) for k in ['SLURM_JOB_ID','SLURM_ARRAY_JOB_ID','SLURM_ARRAY_TASK_ID','SLURM_JOB_GPUS','SLURM_STEP_GPUS','CUDA_VISIBLE_DEVICES']}
evidence.update(nvidia_vulkan_devices=nvidia,cells=list(range(rank,50,4)))
(output/f'slurm_{os.environ["SLURM_JOB_ID"]}_{rank}.json').write_text(json.dumps(evidence,indent=2)+'\n')
env=os.environ.copy();env['PIPER_GPU_INDEX']='0'
subprocess.run([sys.executable,str(root/'scripts/piper.py'),'batch','--output',str(output/f'gpu{rank}'),'--cells',*map(str,range(rank,50,4))],env=env,check=True)
