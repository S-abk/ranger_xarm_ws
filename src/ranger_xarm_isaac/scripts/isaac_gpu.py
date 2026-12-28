"""Keep Isaac Sim on one GPU.

Isaac renders on every GPU in the machine unless told otherwise, and even
with multi-GPU rendering off it reserves about 440 MiB on each of the
others through CUDA. This machine is shared, so both are switched off.
"""
import os


def one_gpu():
    """SimulationApp settings for a single GPU: $ISAACSIM_GPU, default 0.

    Call it before SimulationApp is created. It hides the other GPUs from
    CUDA, which then numbers the one that is left 0; the renderer goes
    through Vulkan, ignores that, and still counts them all.
    """
    gpu = int(os.environ.get('ISAACSIM_GPU', '0'))
    os.environ['CUDA_DEVICE_ORDER'] = 'PCI_BUS_ID'
    os.environ['CUDA_VISIBLE_DEVICES'] = str(gpu)
    print(f'[ranger_xarm_isaac] GPU {gpu} only (ISAACSIM_GPU)', flush=True)
    return {'multi_gpu': False, 'active_gpu': gpu, 'physics_gpu': 0}
