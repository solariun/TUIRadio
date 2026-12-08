// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/usb/UsbMac.cpp
//  Layer:  USB access (no libusb: talks to the operating system directly)
//
//  What this file does
//  -------------------
//  Implements usb::Device on macOS with the IOKit USB "device interface"
//  and "interface interface" COM-style plug-ins (IOUSBLib.h), which is what
//  libusb's darwin backend uses underneath.
//
//    find()         IOServiceGetMatchingServices with a matching dictionary
//                   per (idVendor, idProduct); reads the string properties
//                   and the "locationID" (used as DeviceInfo::path).
//    open()         IOCreatePlugInInterfaceForService + QueryInterface for
//                   IOUSBDeviceInterface500, USBDeviceOpen, SetConfiguration
//                   if the device is unconfigured, finds the interface by
//                   number, USBInterfaceOpen, maps endpoint -> pipeRef.
//    control()      DeviceRequestTO on the default pipe.
//    bulkRead()     ReadPipeTO (synchronous).
//    startStream()  A thread with its own CFRunLoop holding the interface's
//                   async event source; N ReadPipeAsync requests in flight,
//                   each resubmitted from its completion callback.  With
//                   16 x 64 KiB queued the host controller always has a
//                   buffer ready, so 2.4 MS/s (4.8 MB/s) does not drop data.
//    startIsoStream() The same thread and run loop with ReadIsochPipeAsync:
//                   each request covers a whole number of 1 ms bus frames
//                   (8 high-speed microframes each, one IOUSBIsocFrame per
//                   microframe), scheduled back to back from the bus frame
//                   number; a request the host found too old or too new
//                   re-reads the bus clock and is scheduled again.
//
//  How it fits in
//  --------------
//  Selected at compile time (#ifdef __APPLE__); UsbLinux.cpp is the Linux
//  twin.  Links only the system frameworks IOKit and CoreFoundation.
//  macOS has no kernel driver for RTL2832U sticks, so nothing needs to be
//  detached and no permission setup is needed.
//
//  Contributing
//  ------------
//  * All async completions run on the stream thread's run loop, so the
//    callback, resubmission and the in-flight counter need no locking.
//  * The pipe is aborted from the stream thread itself (AbortPipe), then the
//    loop keeps running until every aborted request has called back; only
//    then may the buffers be freed.
//  * The device is untrusted hardware: its strings lose their control
//    characters (cleanUsbString) before anyone prints them, the byte count
//    of a completion is checked against the buffer, and transfer sizes are
//    bounded (kMaxTransfer) before they become UInt32.  Never needs root.
// ============================================================================
#ifdef __APPLE__

#include "UsbDevice.h"

#include <atomic>
#include <cstdio>
#include <mutex>
#include <thread>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>

namespace usb {

namespace {

typedef IOUSBDeviceInterface500 UsbDeviceIf;      // DeviceRequestTO, USBDeviceOpen...
typedef IOUSBInterfaceInterface500 UsbInterfaceIf;  // ReadPipeTO, ReadPipeAsync...

// IOReturn -> readable text with the hex code.
std::string ioText(IOReturn code) {
    const char* name = "error";
    switch (code) {
        case kIOReturnExclusiveAccess: name = "exclusive access (device in use by another program)"; break;
        case kIOReturnNoDevice: name = "no such device (unplugged?)"; break;
        case kIOReturnNotResponding: name = "device not responding"; break;
        case kIOReturnNotOpen: name = "device not open"; break;
        case kIOReturnAborted: name = "aborted"; break;
        case kIOReturnNotPrivileged: name = "not privileged"; break;
        case kIOUSBPipeStalled: name = "pipe stalled"; break;
        case kIOUSBTransactionTimeout: name = "timed out"; break;
        default: break;
    }
    char buffer[96];
    std::snprintf(buffer, sizeof buffer, "%s (0x%08x)", name, static_cast<unsigned>(code));
    return buffer;
}

// The largest single bulk transfer we ask IOKit for.
const std::size_t kMaxTransfer = 16u * 1024u * 1024u;

// A USB string as text: ASCII control characters become '?' (programs
// printing it still use their own printable()).
std::string cleanUsbString(const std::string& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size() && o.size() < 126; ++i) {
        unsigned char c = static_cast<unsigned char>(s[i]);
        o += (c < 0x20 || c == 0x7F) ? '?' : static_cast<char>(c);
    }
    return o;
}

// Reads a CFString registry property of `service` as UTF-8 ("" if absent).
std::string stringProperty(io_service_t service, const char* key) {
    std::string result;
    CFStringRef cfKey = CFStringCreateWithCString(kCFAllocatorDefault, key, kCFStringEncodingUTF8);
    CFTypeRef value = IORegistryEntryCreateCFProperty(service, cfKey, kCFAllocatorDefault, 0);
    CFRelease(cfKey);
    if (value) {
        if (CFGetTypeID(value) == CFStringGetTypeID()) {
            char buffer[256];
            if (CFStringGetCString(static_cast<CFStringRef>(value), buffer, sizeof buffer, kCFStringEncodingUTF8)) {
                result = buffer;
            }
        }
        CFRelease(value);
    }
    return result;
}

// Reads a CFNumber registry property of `service` (false if absent).
bool numberProperty(io_service_t service, const char* key, long long& out) {
    bool ok = false;
    CFStringRef cfKey = CFStringCreateWithCString(kCFAllocatorDefault, key, kCFStringEncodingUTF8);
    CFTypeRef value = IORegistryEntryCreateCFProperty(service, cfKey, kCFAllocatorDefault, 0);
    CFRelease(cfKey);
    if (value) {
        if (CFGetTypeID(value) == CFNumberGetTypeID()) {
            ok = CFNumberGetValue(static_cast<CFNumberRef>(value), kCFNumberLongLongType, &out);
        }
        CFRelease(value);
    }
    return ok;
}

// Puts an integer into a matching dictionary.
void setDictNumber(CFMutableDictionaryRef dict, const char* key, int value) {
    CFStringRef cfKey = CFStringCreateWithCString(kCFAllocatorDefault, key, kCFStringEncodingUTF8);
    CFNumberRef number = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &value);
    CFDictionarySetValue(dict, cfKey, number);
    CFRelease(number);
    CFRelease(cfKey);
}

// Every IOKit service of class `className` with this vendor/product id.
// The caller must IOObjectRelease() each returned service.
std::vector<io_service_t> matchServices(const char* className, std::uint16_t vid, std::uint16_t pid) {
    std::vector<io_service_t> services;
    CFMutableDictionaryRef match = IOServiceMatching(className);
    if (!match) return services;
    setDictNumber(match, kUSBVendorID, vid);
    setDictNumber(match, kUSBProductID, pid);
    io_iterator_t iterator = 0;
    // MACH_PORT_NULL = "the default main port" (avoids the deprecated
    // kIOMasterPortDefault / the 12.0+-only kIOMainPortDefault).
    // IOServiceGetMatchingServices consumes the dictionary reference.
    if (IOServiceGetMatchingServices(MACH_PORT_NULL, match, &iterator) != KERN_SUCCESS) return services;
    while (io_service_t service = IOIteratorNext(iterator)) services.push_back(service);
    IOObjectRelease(iterator);
    return services;
}

// Modern macOS (10.11+) publishes devices as IOUSBHostDevice; older ones
// as IOUSBDevice.  Try the new class first.
std::vector<io_service_t> matchDevices(std::uint16_t vid, std::uint16_t pid) {
    std::vector<io_service_t> services = matchServices("IOUSBHostDevice", vid, pid);
    if (services.empty()) services = matchServices(kIOUSBDeviceClassName, vid, pid);
    return services;
}

std::string locationText(io_service_t service) {
    long long location = 0;
    if (!numberProperty(service, kUSBDevicePropertyLocationID, location)) return std::string();
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "0x%08llx", static_cast<unsigned long long>(location));
    return buffer;
}

// ---------------------------------------------------------------------------
//  MacDevice: an opened device + one opened interface.
// ---------------------------------------------------------------------------
class MacDevice : public Device {
public:
    MacDevice(UsbDeviceIf** dev, bool deviceOpen, UsbInterfaceIf** intf, CFRunLoopSourceRef source)
        : dev_(dev), deviceOpen_(deviceOpen), intf_(intf), source_(source), running_(false), inFlight_(0),
          pipe_(0), consecutiveErrors_(0), iso_(false), packetSize_(0), packetsPer_(0), nextFrame_(0) {}

    ~MacDevice() {
        stopStream();
        if (source_) CFRelease(source_);
        (*intf_)->USBInterfaceClose(intf_);
        (*intf_)->Release(intf_);
        if (deviceOpen_) (*dev_)->USBDeviceClose(dev_);
        (*dev_)->Release(dev_);
    }

    int control(std::uint8_t requestType, std::uint8_t request, std::uint16_t value, std::uint16_t index,
                std::uint8_t* data, std::uint16_t length, unsigned timeoutMs) {
        IOUSBDevRequestTO req;
        req.bmRequestType = requestType;
        req.bRequest = request;
        req.wValue = value;
        req.wIndex = index;
        req.wLength = length;
        req.pData = data;
        req.wLenDone = 0;
        req.noDataTimeout = timeoutMs;
        req.completionTimeout = timeoutMs;
        // DeviceRequestTO works without USBDeviceOpen for vendor requests;
        // fall back to the interface's control pipe if the system disagrees.
        IOReturn rc = (*dev_)->DeviceRequestTO(dev_, &req);
        if (rc == kIOReturnNotOpen) {
            req.wLenDone = 0;
            rc = (*intf_)->ControlRequestTO(intf_, 0, &req);
        }
        if (rc != kIOReturnSuccess) {
            setError("USB control transfer failed: " + ioText(rc));
            return -1;
        }
        return static_cast<int>(req.wLenDone);
    }

    int bulkRead(std::uint8_t endpoint, std::uint8_t* data, std::size_t length, unsigned timeoutMs) {
        UInt8 pipe = pipeFor(endpoint | 0x80u);
        if (pipe == 0) {
            setError("USB bulk read: no such IN endpoint");
            return -1;
        }
        UInt32 size = static_cast<UInt32>(length > kMaxTransfer ? kMaxTransfer : length);
        IOReturn rc = (*intf_)->ReadPipeTO(intf_, pipe, data, &size, timeoutMs, timeoutMs);
        if (rc == kIOUSBTransactionTimeout || rc == kIOUSBPipeStalled) {
            // After a timeout or stall IOKit wants the data toggle reset on
            // both ends before the pipe is used again.
            (*intf_)->ClearPipeStallBothEnds(intf_, pipe);
        }
        if (rc != kIOReturnSuccess) {
            setError("USB bulk read failed: " + ioText(rc));
            return -1;
        }
        return static_cast<int>(size);
    }

    bool reset() {
        stopStream();
        if (!deviceOpen_) {
            setError("USB reset: the device is not open (another program holds it)");
            return false;
        }
        IOReturn rc = (*dev_)->USBDeviceReEnumerate(dev_, 0);
        if (rc != kIOReturnSuccess) {
            setError("USB reset failed: " + ioText(rc));
            return false;
        }
        return true;
    }

    bool setAltSetting(int alt) {
        if (alt < 0 || alt > 255) return false;
        IOReturn rc = (*intf_)->SetAlternateInterface(intf_, static_cast<UInt8>(alt));
        if (rc != kIOReturnSuccess) {
            setError("USB: cannot select alternate setting: " + ioText(rc));
            return false;
        }
        return true;
    }

    bool startIsoStream(std::uint8_t endpoint, std::size_t packetSize, int packetsPerTransfer, int transfers,
                        BulkCallback callback) {
        stopStream();
        if (packetSize == 0 || packetSize > 3u * 1024u || packetsPerTransfer < 8 || packetsPerTransfer > 1024 ||
            packetsPerTransfer % 8 != 0) {
            setError("startIsoStream: bad packet size or count");
            return false;
        }
        iso_ = true;
        packetSize_ = packetSize;
        packetsPer_ = packetsPerTransfer;
        frameLists_.assign(static_cast<std::size_t>(transfers > 0 && transfers <= 256 ? transfers : 1),
                           std::vector<IOUSBIsocFrame>(static_cast<std::size_t>(packetsPerTransfer)));
        nextFrame_ = 0;
        return begin(endpoint, packetSize * static_cast<std::size_t>(packetsPerTransfer), transfers, callback);
    }

    bool startStream(std::uint8_t endpoint, std::size_t transferSize, int transfers, BulkCallback callback) {
        stopStream();
        iso_ = false;
        return begin(endpoint, transferSize, transfers, callback);
    }

    bool begin(std::uint8_t endpoint, std::size_t transferSize, int transfers, BulkCallback callback) {
        if (transfers < 1 || transfers > 256 || transferSize == 0 || transferSize > kMaxTransfer) {
            setError("startStream: bad transfer count or size");
            return false;
        }
        pipe_ = pipeFor(endpoint | 0x80u);
        if (pipe_ == 0) {
            setError("USB stream: no such IN endpoint");
            return false;
        }
        callback_ = callback;
        buffers_.assign(static_cast<std::size_t>(transfers), std::vector<std::uint8_t>(transferSize));
        slots_.assign(static_cast<std::size_t>(transfers), Slot());
        for (std::size_t i = 0; i < slots_.size(); ++i) {
            slots_[i].self = this;
            slots_[i].index = i;
        }
        consecutiveErrors_ = 0;
        inFlight_ = 0;
        running_.store(true);
        // Start from a clean data toggle on both ends (harmless if fine).
        if (!iso_) (*intf_)->ClearPipeStallBothEnds(intf_, pipe_);

        // The thread reports (within microseconds) whether its first
        // submissions worked: -1 = not yet, 0 = failed, 1 = streaming.
        startOk_.store(-1);
        thread_ = std::thread(&MacDevice::streamLoop, this);
        while (startOk_.load() < 0) std::this_thread::yield();
        if (startOk_.load() == 0) {
            thread_.join();
            running_.store(false);
            return false;
        }
        return true;
    }

    void stopStream() {
        running_.store(false);
        if (thread_.joinable()) thread_.join();
    }

    std::string lastError() const {
        std::lock_guard<std::mutex> lock(errorMutex_);
        return error_;
    }

private:
    // refcon for each async read: which device and which buffer.
    struct Slot {
        MacDevice* self;
        std::size_t index;
        Slot() : self(0), index(0) {}
    };

    void setError(const std::string& text) {
        std::lock_guard<std::mutex> lock(errorMutex_);
        error_ = text;
    }

    // Finds the pipeRef (1..n) of an endpoint address such as 0x81.
    UInt8 pipeFor(unsigned endpointAddress) {
        UInt8 count = 0;
        if ((*intf_)->GetNumEndpoints(intf_, &count) != kIOReturnSuccess) return 0;
        for (UInt8 pipe = 1; pipe <= count; ++pipe) {
            UInt8 direction = 0, number = 0, type = 0, interval = 0;
            UInt16 maxPacket = 0;
            if ((*intf_)->GetPipeProperties(intf_, pipe, &direction, &number, &type, &maxPacket, &interval) !=
                kIOReturnSuccess) {
                continue;
            }
            unsigned address = number | (direction == kUSBIn ? 0x80u : 0u);
            if (address == endpointAddress) return pipe;
        }
        return 0;
    }

    // The bus frame (1 ms) the next isochronous request starts on: a few
    // frames ahead of now when unknown or already past.
    bool scheduleFrame() {
        UInt64 now = 0;
        AbsoluteTime at;
        IOReturn rc = (*intf_)->GetBusFrameNumber(intf_, &now, &at);
        if (rc != kIOReturnSuccess) {
            setError("USB stream: GetBusFrameNumber failed: " + ioText(rc));
            return false;
        }
        if (nextFrame_ <= now + 1) nextFrame_ = now + 4;
        return true;
    }

    bool submitIso(std::size_t i) {
        if (!scheduleFrame()) return false;
        std::vector<IOUSBIsocFrame>& frames = frameLists_[i];
        for (std::size_t k = 0; k < frames.size(); ++k) {
            frames[k].frStatus = kIOReturnSuccess;
            frames[k].frReqCount = static_cast<UInt16>(packetSize_);
            frames[k].frActCount = 0;
        }
        IOReturn rc = (*intf_)->ReadIsochPipeAsync(intf_, pipe_, &buffers_[i][0], nextFrame_,
                                                   static_cast<UInt32>(frames.size()), &frames[0],
                                                   &MacDevice::readDone, &slots_[i]);
        if (rc == kIOReturnIsoTooOld || rc == kIOReturnIsoTooNew) {  // the bus moved on: once more
            nextFrame_ = 0;
            if (!scheduleFrame()) return false;
            rc = (*intf_)->ReadIsochPipeAsync(intf_, pipe_, &buffers_[i][0], nextFrame_,
                                              static_cast<UInt32>(frames.size()), &frames[0], &MacDevice::readDone,
                                              &slots_[i]);
        }
        if (rc != kIOReturnSuccess) {
            setError("USB stream: ReadIsochPipeAsync failed: " + ioText(rc));
            return false;
        }
        nextFrame_ += frames.size() / 8;  // high speed: 8 microframes a frame
        ++inFlight_;
        return true;
    }

    bool submit(std::size_t i) {
        if (iso_) return submitIso(i);
        IOReturn rc = (*intf_)->ReadPipeAsync(intf_, pipe_, &buffers_[i][0], static_cast<UInt32>(buffers_[i].size()),
                                              &MacDevice::readDone, &slots_[i]);
        if (rc != kIOReturnSuccess) {
            setError("USB stream: ReadPipeAsync failed: " + ioText(rc));
            return false;
        }
        ++inFlight_;
        return true;
    }

    // IOAsyncCallback1: runs on the stream thread's run loop.
    static void readDone(void* refcon, IOReturn result, void* arg0) {
        Slot* slot = static_cast<Slot*>(refcon);
        slot->self->completed(slot->index, result, static_cast<std::size_t>(reinterpret_cast<std::uintptr_t>(arg0)));
    }

    void completed(std::size_t i, IOReturn result, std::size_t bytes) {
        --inFlight_;
        bool keep = running_.load();
        if (iso_ && result != kIOReturnAborted && result != kIOReturnNoDevice && result != kIOReturnNotResponding) {
            // Each microframe's data sits at its slot (k x packet size);
            // short and empty ones are normal.  A request that missed its
            // frames (too old / new) just gets rescheduled.
            const std::vector<IOUSBIsocFrame>& frames = frameLists_[i];
            bool any = false;
            for (std::size_t k = 0; k < frames.size(); ++k) {
                const IOReturn st = frames[k].frStatus;
                std::size_t n = frames[k].frActCount;
                if (n > packetSize_) n = packetSize_;
                if ((st == kIOReturnSuccess || st == kIOReturnUnderrun) && n > 0) {
                    any = true;
                    if (keep && callback_) callback_(&buffers_[i][k * packetSize_], n);
                }
            }
            if (result == kIOReturnIsoTooOld || result == kIOReturnIsoTooNew) nextFrame_ = 0;
            consecutiveErrors_ = any ? 0 : consecutiveErrors_ + 1;
            if (consecutiveErrors_ > 200) {
                setError("USB stream: no isochronous data, last " + ioText(result));
                running_.store(false);
                keep = false;
            }
        } else if (result == kIOReturnSuccess) {
            consecutiveErrors_ = 0;
            if (bytes > buffers_[i].size()) bytes = buffers_[i].size();  // (never past the buffer)
            if (keep && bytes > 0 && callback_) callback_(&buffers_[i][0], bytes);
        } else if (result == kIOReturnAborted) {
            keep = false;  // we are stopping
        } else if (result == kIOReturnNoDevice || result == kIOReturnNotResponding) {
            setError("USB device was unplugged: " + ioText(result));
            running_.store(false);
            keep = false;
        } else {
            if (result == kIOUSBPipeStalled) (*intf_)->ClearPipeStallBothEnds(intf_, pipe_);
            if (++consecutiveErrors_ > 50) {
                setError("USB stream: too many errors, last " + ioText(result));
                running_.store(false);
                keep = false;
            }
        }
        if (keep && running_.load()) submit(i);
    }

    void streamLoop() {
        CFRunLoopRef loop = CFRunLoopGetCurrent();
        CFRunLoopAddSource(loop, source_, kCFRunLoopDefaultMode);
        int submitted = 0;
        for (std::size_t i = 0; i < buffers_.size(); ++i) {
            if (submit(i)) ++submitted;
        }
        startOk_.store(submitted > 0 ? 1 : 0);
        if (submitted > 0) {
            // Stream until asked to stop (or every request died).
            while (running_.load() && inFlight_ > 0) {
                CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.1, true);
            }
            // Abort what is still queued and let the aborted requests call
            // back (each must, before its buffer may be freed).  Bounded
            // wait so an unplugged stick cannot hang the program.
            if (inFlight_ > 0) (*intf_)->AbortPipe(intf_, pipe_);
            for (int i = 0; i < 40 && inFlight_ > 0; ++i) {
                CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.05, true);
            }
        }
        CFRunLoopRemoveSource(loop, source_, kCFRunLoopDefaultMode);
        running_.store(false);
    }

    UsbDeviceIf** dev_;
    bool deviceOpen_;
    UsbInterfaceIf** intf_;
    CFRunLoopSourceRef source_;

    std::thread thread_;
    std::atomic<bool> running_;
    std::atomic<int> startOk_;
    int inFlight_;  // only touched on the stream thread
    UInt8 pipe_;
    int consecutiveErrors_;
    BulkCallback callback_;
    std::vector<std::vector<std::uint8_t> > buffers_;
    std::vector<Slot> slots_;
    // Isochronous streams only.
    bool iso_;
    std::size_t packetSize_;
    int packetsPer_;
    UInt64 nextFrame_;  // bus frame of the next request
    std::vector<std::vector<IOUSBIsocFrame> > frameLists_;

    mutable std::mutex errorMutex_;
    std::string error_;
};

// Creates a COM-style plug-in of `pluginType` for `service` and queries it
// for `interfaceId`.  Returns 0 on failure.
void** queryPlugin(io_service_t service, CFUUIDRef pluginType, CFUUIDRef interfaceId, std::string& error) {
    IOCFPlugInInterface** plugin = 0;
    SInt32 score = 0;
    kern_return_t kr = IOCreatePlugInInterfaceForService(service, pluginType, kIOCFPlugInInterfaceID, &plugin, &score);
    if (kr != KERN_SUCCESS || !plugin) {
        error = "IOCreatePlugInInterfaceForService failed: " + ioText(kr);
        return 0;
    }
    void** result = 0;
    HRESULT hr = (*plugin)->QueryInterface(plugin, CFUUIDGetUUIDBytes(interfaceId), reinterpret_cast<LPVOID*>(&result));
    (*plugin)->Release(plugin);
    if (hr != S_OK || !result) {
        error = "QueryInterface for the USB interface failed";
        return 0;
    }
    return result;
}

}  // namespace

// ---------------------------------------------------------------------------
//  Device::find
// ---------------------------------------------------------------------------
std::vector<DeviceInfo> Device::find(const std::vector<std::pair<std::uint16_t, std::uint16_t> >& ids) {
    std::vector<DeviceInfo> found;
    for (std::size_t k = 0; k < ids.size(); ++k) {
        std::vector<io_service_t> services = matchDevices(ids[k].first, ids[k].second);
        for (std::size_t i = 0; i < services.size(); ++i) {
            DeviceInfo info;
            info.vendorId = ids[k].first;
            info.productId = ids[k].second;
            info.manufacturer = cleanUsbString(stringProperty(services[i], kUSBVendorString));
            info.product = cleanUsbString(stringProperty(services[i], kUSBProductString));
            info.serial = cleanUsbString(stringProperty(services[i], kUSBSerialNumberString));
            info.path = locationText(services[i]);
            found.push_back(info);
            IOObjectRelease(services[i]);
        }
    }
    return found;
}

// ---------------------------------------------------------------------------
//  Device::open
// ---------------------------------------------------------------------------
std::unique_ptr<Device> Device::open(const DeviceInfo& info, int interfaceNumber, std::string& error) {
    // Find the service again by vendor/product + location.
    io_service_t service = 0;
    std::vector<io_service_t> services = matchDevices(info.vendorId, info.productId);
    for (std::size_t i = 0; i < services.size(); ++i) {
        if (!service && (info.path.empty() || locationText(services[i]) == info.path)) {
            service = services[i];
        } else {
            IOObjectRelease(services[i]);
        }
    }
    if (!service) {
        error = "USB device " + info.path + " is no longer present";
        return std::unique_ptr<Device>();
    }

    UsbDeviceIf** dev = reinterpret_cast<UsbDeviceIf**>(
        queryPlugin(service, kIOUSBDeviceUserClientTypeID, kIOUSBDeviceInterfaceID500, error));
    IOObjectRelease(service);
    if (!dev) return std::unique_ptr<Device>();

    // Opening the device is only needed to change its configuration; if
    // something else holds it we can still use the interface.
    bool deviceOpen = (*dev)->USBDeviceOpen(dev) == kIOReturnSuccess;
    UInt8 config = 0;
    if ((*dev)->GetConfiguration(dev, &config) == kIOReturnSuccess && config == 0) {
        IOUSBConfigurationDescriptorPtr descriptor = 0;
        if (deviceOpen && (*dev)->GetConfigurationDescriptorPtr(dev, 0, &descriptor) == kIOReturnSuccess) {
            (*dev)->SetConfiguration(dev, descriptor->bConfigurationValue);
        }
    }

    // Walk the interfaces of the active configuration for ours.  A vendor
    // device no system driver claims (an MSi2500) may report configuration
    // 1 yet publish no interfaces until it is set again: once more then.
    IOUSBFindInterfaceRequest request;
    request.bInterfaceClass = kIOUSBFindInterfaceDontCare;
    request.bInterfaceSubClass = kIOUSBFindInterfaceDontCare;
    request.bInterfaceProtocol = kIOUSBFindInterfaceDontCare;
    request.bAlternateSetting = kIOUSBFindInterfaceDontCare;
    io_iterator_t iterator = 0;
    UsbInterfaceIf** intf = 0;
    for (int attempt = 0; attempt < 2 && !intf; ++attempt) {
    if (attempt == 1) {
        IOUSBConfigurationDescriptorPtr descriptor = 0;
        if (!deviceOpen || (*dev)->GetConfigurationDescriptorPtr(dev, 0, &descriptor) != kIOReturnSuccess ||
            (*dev)->SetConfiguration(dev, descriptor->bConfigurationValue) != kIOReturnSuccess) {
            break;
        }
    }
    if ((*dev)->CreateInterfaceIterator(dev, &request, &iterator) == kIOReturnSuccess) {
        while (io_service_t candidate = IOIteratorNext(iterator)) {
            if (!intf) {
                UsbInterfaceIf** maybe = reinterpret_cast<UsbInterfaceIf**>(
                    queryPlugin(candidate, kIOUSBInterfaceUserClientTypeID, kIOUSBInterfaceInterfaceID500, error));
                if (maybe) {
                    UInt8 number = 0;
                    if ((*maybe)->GetInterfaceNumber(maybe, &number) == kIOReturnSuccess &&
                        number == interfaceNumber) {
                        intf = maybe;
                    } else {
                        (*maybe)->Release(maybe);
                    }
                }
            }
            IOObjectRelease(candidate);
        }
        IOObjectRelease(iterator);
    }
    }
    if (!intf) {
        if (error.empty()) error = "USB interface not found";
        if (deviceOpen) (*dev)->USBDeviceClose(dev);
        (*dev)->Release(dev);
        return std::unique_ptr<Device>();
    }

    IOReturn rc = (*intf)->USBInterfaceOpen(intf);
    if (rc != kIOReturnSuccess) {
        error = "Cannot open the USB interface: " + ioText(rc);
        if (rc == kIOReturnExclusiveAccess) error += ".  Is another program (gqrx, rtl_sdr, SDR++...) using the stick?";
        (*intf)->Release(intf);
        if (deviceOpen) (*dev)->USBDeviceClose(dev);
        (*dev)->Release(dev);
        return std::unique_ptr<Device>();
    }

    // The run-loop source that delivers ReadPipeAsync completions.
    CFRunLoopSourceRef source = 0;
    rc = (*intf)->CreateInterfaceAsyncEventSource(intf, &source);
    if (rc != kIOReturnSuccess || !source) {
        error = "Cannot create the USB async event source: " + ioText(rc);
        (*intf)->USBInterfaceClose(intf);
        (*intf)->Release(intf);
        if (deviceOpen) (*dev)->USBDeviceClose(dev);
        (*dev)->Release(dev);
        return std::unique_ptr<Device>();
    }

    error.clear();
    return std::unique_ptr<Device>(new MacDevice(dev, deviceOpen, intf, source));
}

}  // namespace usb

#endif  // __APPLE__
