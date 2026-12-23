"""Non-exclusive IOHIDManager listener for Nintendo 057e:2006 only."""
import ctypes as c
import plistlib
import time


def listen(pad, done):
    cf = c.CDLL("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")
    io = c.CDLL("/System/Library/Frameworks/IOKit.framework/IOKit")
    system = c.CDLL("/usr/lib/libSystem.B.dylib")
    ptr, uint = c.c_void_p, c.c_uint32

    def bind(lib, name, result, *args):
        call = getattr(lib, name)
        call.restype, call.argtypes = result, args
        return call

    # Keep the original event time. A stalled Python thread must not make
    # old, queued joystick events look like freshly received commands.
    scale = (uint * 2)()
    if bind(system, "mach_timebase_info", c.c_int, ptr)(scale) != 0:
        raise RuntimeError("无法读取系统时钟")
    clock = bind(system, "mach_absolute_time", c.c_uint64)
    seconds = scale[0] / scale[1] * 1e-9
    devices = set()

    def changed():
        pad.offline("多个左手柄" if len(devices) > 1 else "等待输入" if devices else "未连接")

    @c.CFUNCTYPE(None, ptr, c.c_int, ptr, ptr)
    def added(context, result, sender, device):
        if not result:
            devices.add(device)
            changed()

    @c.CFUNCTYPE(None, ptr, c.c_int, ptr, ptr)
    def removed(context, result, sender, device):
        devices.discard(device)
        changed()

    @c.CFUNCTYPE(None, ptr, c.c_int, ptr, c.c_int, uint, ptr, c.c_long, c.c_uint64)
    def report(context, result, sender, kind, rid, buffer, length, timestamp):
        if len(devices) != 1 or sender not in devices:
            return
        if result or not buffer or not 0 < length <= 362:
            pad.offline("读取失败")
            return
        age = (clock() - timestamp) * seconds
        if age < 0:
            pad.offline("时间戳无效")
            return
        pad.report(c.string_at(buffer, length), time.monotonic() - age)

    release = bind(cf, "CFRelease", None, ptr)
    mode = ptr.in_dll(cf, "kCFRunLoopDefaultMode")
    loop = bind(cf, "CFRunLoopGetCurrent", ptr)()
    run = bind(cf, "CFRunLoopRunInMode", c.c_int, ptr, c.c_double, c.c_bool)
    props = plistlib.dumps({"VendorID": 0x057E, "ProductID": 0x2006})
    data = bind(cf, "CFDataCreate", ptr, ptr, c.c_char_p, c.c_long)(None, props, len(props))
    match = bind(cf, "CFPropertyListCreateWithData", ptr, ptr, ptr, c.c_long, ptr, ptr)(
        None, data, 0, None, None)
    release(data)
    if not match:
        raise RuntimeError("无法创建 Joy-Con 设备过滤器")
    manager = bind(io, "IOHIDManagerCreate", ptr, ptr, uint)(None, 0)
    if not manager:
        release(match)
        raise RuntimeError("无法创建 IOHIDManager")
    try:
        bind(io, "IOHIDManagerSetDeviceMatching", None, ptr, ptr)(manager, match)
        for name, callback in (("DeviceMatching", added), ("DeviceRemoval", removed),
                               ("InputReportWithTimeStamp", report)):
            bind(io, "IOHIDManagerRegister" + name + "Callback", None, ptr, ptr, ptr)(
                manager, callback, None)
        bind(io, "IOHIDManagerScheduleWithRunLoop", None, ptr, ptr, ptr)(manager, loop, mode)
        result = bind(io, "IOHIDManagerOpen", uint, ptr, uint)(manager, 0)
        if result:
            raise OSError(f"IOHIDManagerOpen 0x{result:x}")
        while not done.is_set():
            run(mode, 0.1, False)
    finally:
        bind(io, "IOHIDManagerUnscheduleFromRunLoop", None, ptr, ptr, ptr)(manager, loop, mode)
        bind(io, "IOHIDManagerClose", uint, ptr, uint)(manager, 0)
        release(manager)
        release(match)
