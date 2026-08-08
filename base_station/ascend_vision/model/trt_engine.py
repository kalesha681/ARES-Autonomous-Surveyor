import pycuda.driver as cuda
import pycuda.autoinit
import tensorrt as trt
import numpy as np
import logging
from typing import Dict, Tuple  # <--- ADD THIS LINE


class DINOv2FPNEngine:
    def __init__(self, engine_path: str):
        self.logger = logging.getLogger(__name__)
        self.trt_logger = trt.Logger(trt.Logger.ERROR)
        with open(engine_path, "rb") as f, trt.Runtime(self.trt_logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        self.context = self.engine.create_execution_context()
        self.stream = cuda.Stream()
        
        self.num_io = self.engine.num_io_tensors
        self.d_ptrs = {} # Store pointer addresses
        self.d_allocs = {} # Store actual allocation objects
        self.d_sizes = {} # Store sizes in bytes

    def _allocate_memory(self, input_shape: tuple):
        # Set dynamic shape
        input_name = self.engine.get_tensor_name(0)
        self.context.set_input_shape(input_name, input_shape)
        
        for i in range(self.num_io):
            name = self.engine.get_tensor_name(i)
            shape = self.context.get_tensor_shape(name)
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            size = trt.volume(shape) * np.dtype(dtype).itemsize
            
            # Reallocate if buffer size has grown
            if name not in self.d_allocs or self.d_sizes[name] < size:
                self.d_allocs[name] = cuda.mem_alloc(size)
                self.d_sizes[name] = size
                self.d_ptrs[name] = int(self.d_allocs[name])
                
            # Crucial: Register the address with the execution context
            self.context.set_tensor_address(name, self.d_ptrs[name])

    def infer(self, input_tensor: np.ndarray) -> Dict[str, np.ndarray]:
        # MUST hold the contiguous array in a local variable so it doesn't get garbage 
        # collected before the asynchronous cuda memcpy finishes!
        batch_tensor = np.ascontiguousarray(np.expand_dims(input_tensor, axis=0))
        self._allocate_memory(batch_tensor.shape)
        
        # Copy Input
        input_name = self.engine.get_tensor_name(0)
        cuda.memcpy_htod(self.d_allocs[input_name], batch_tensor)
        
        # Execute
        self.context.execute_async_v3(stream_handle=self.stream.handle)
        
        # CRITICAL: Synchronize BEFORE reading outputs!
        # execute_async_v3 is async — output buffers contain garbage until sync.
        self.stream.synchronize()
        
        # Copy Outputs (now safe to read)
        results = {}
        for i in range(self.num_io):
            name = self.engine.get_tensor_name(i)
            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.OUTPUT:
                shape = self.context.get_tensor_shape(name)
                dtype = trt.nptype(self.engine.get_tensor_dtype(name))
                output_array = np.empty(shape, dtype=dtype)
                cuda.memcpy_dtoh(output_array, self.d_allocs[name])
                results[name] = output_array[0]
        
        return results
