// SPDX-License-Identifier: GPL-2.0-or-later WITH SANE-exception

#ifndef BACKEND_OPTICBOOK4800_USB_TRANSPORT_H
#define BACKEND_OPTICBOOK4800_USB_TRANSPORT_H

/** @file @brief Borrowed transaction contract and exclusive libusb transport. */
#include <cstddef>
#include <cstdint>
#include <stdexcept>

struct libusb_context;
struct libusb_device_handle;

namespace opticbook4800 {

/**
 * @brief Exclusive transport borrowed from the caller, not an owned device.
 *
 * Transfers return the exact completed byte count or a negative error. The
 * transport must not retry partial control/bulk transfers. The entire device
 * session (including all other possible USB users) must be exclusively owned;
 * the session owner must serialize access; this interface does not lock unrelated callers.
 */
class ScanUsbTransactions {
public:
    virtual ~ScanUsbTransactions() = default;
    /**
     * @brief Receives a USB control data stage without retry.
     * @param request_type USB bmRequestType (IN direction).
     * @param request USB bRequest.
     * @param value USB wValue.
     * @param index USB wIndex.
     * @param data Writable buffer of length bytes.
     * @param length Requested byte count, representable by USB wLength.
     * @param timeout_ms Timeout in milliseconds.
     * @return Completed byte count, or a negative transport error.
     */
    virtual int control_in(std::uint8_t request_type, std::uint8_t request,
                           std::uint16_t value, std::uint16_t index,
                           std::uint8_t* data, unsigned length, unsigned timeout_ms) = 0;
    /**
     * @brief Sends a USB control data stage without retry.
     * @param request_type USB bmRequestType (OUT direction).
     * @param request USB bRequest.
     * @param value USB wValue.
     * @param index USB wIndex.
     * @param data Source buffer of length bytes.
     * @param length Requested byte count, representable by USB wLength.
     * @param timeout_ms Timeout in milliseconds.
     * @return Completed byte count, or a negative transport error.
     */
    virtual int control_out(std::uint8_t request_type, std::uint8_t request,
                            std::uint16_t value, std::uint16_t index,
                            const std::uint8_t* data, unsigned length,
                            unsigned timeout_ms) = 0;
    /**
     * @brief Reads one bulk transfer into a writable buffer.
     * @param endpoint USB IN endpoint address including its direction bit.
     * @param data Writable buffer of length bytes.
     * @param length Requested byte count, within the transport limit.
     * @param timeout_ms Timeout in milliseconds.
     * @return Completed byte count or negative error; never retry a partial transfer.
     */
    virtual int bulk_in(std::uint8_t endpoint, std::uint8_t* data,
                        std::size_t length, unsigned timeout_ms) = 0;
    /**
     * @brief Writes one bulk transfer from a source buffer.
     * @param endpoint USB OUT endpoint address.
     * @param data Source buffer of length bytes.
     * @param length Requested byte count, within the transport limit.
     * @param timeout_ms Timeout in milliseconds.
     * @return Completed byte count or negative error; never retry a partial transfer.
     */
    virtual int bulk_out(std::uint8_t endpoint, const std::uint8_t* data,
                         std::size_t length, unsigned timeout_ms) = 0;
    /** @brief Waits the requested duration in milliseconds (simulation may record it instead). */
    virtual void pause_ms(unsigned duration_ms) = 0;
};

/** Message of a refused claim of interface 0 (another handle holds it). */
extern const char* const kClaimFailure;

/**
 * Another handle holds interface 0 (for instance a panel-button poll, which
 * keeps it for one bounded read). The SANE backend retries the claim, and only
 * the claim, for a short time; the type, not the message, identifies the case.
 */
class ScannerClaimFailed : public std::runtime_error {
public:
    ScannerClaimFailed() : std::runtime_error(kClaimFailure) {}
};

/** USB permissions denied before any transfer. */
class ScannerUsbAccessDenied : public std::runtime_error {
public:
    ScannerUsbAccessDenied() : std::runtime_error(
        "USB access denied; check udev rules and active local session or scanner group") {}
};

/**
 * Exclusive libusb transport: one device, interface 0, no retries. Every
 * control-IN is followed by the Windows 0.1-ms host pause (see
 * opticbook4800_usb_pacing.h); writes and bulk transfers are not delayed.
 */
class LibusbTransactions final : public ScanUsbTransactions {
public:
    /**
     * @brief Opens the unique matching device and claims interface 0 exclusively.
     * @throws std::runtime_error If enumeration, selection, opening or claiming fails.
     */
    LibusbTransactions();
    /** @brief Releases the claimed interface, device handle and libusb context. */
    ~LibusbTransactions() override;
    LibusbTransactions(const LibusbTransactions&) = delete;
    LibusbTransactions& operator=(const LibusbTransactions&) = delete;

    /** @see ScanUsbTransactions::control_in() */
    int control_in(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                   std::uint16_t index, std::uint8_t* data, unsigned length,
                   unsigned timeout_ms) override;
    /** @see ScanUsbTransactions::control_out() */
    int control_out(std::uint8_t type, std::uint8_t request, std::uint16_t value,
                    std::uint16_t index, const std::uint8_t* data, unsigned length,
                    unsigned timeout_ms) override;
    /** @copydoc ScanUsbTransactions::bulk_in */
    int bulk_in(std::uint8_t endpoint, std::uint8_t* data, std::size_t length,
                unsigned timeout_ms) override;
    /** @copydoc ScanUsbTransactions::bulk_out */
    int bulk_out(std::uint8_t endpoint, const std::uint8_t* data, std::size_t length,
                 unsigned timeout_ms) override;
    /** @copydoc ScanUsbTransactions::pause_ms */
    void pause_ms(unsigned duration_ms) override;
    /** Linux bus/address of this USB attachment; different after a re-enumeration. */
    unsigned connection_id() const noexcept { return connection_id_; }

private:
    /**
     * Runs one libusb bulk transfer; returns the transferred byte count on success or the libusb
     * error code, with no retry.
     */
    int bulk(std::uint8_t endpoint, unsigned char* data, std::size_t length,
             unsigned timeout_ms);
    /**
     * Releases the claimed interface, device handle and libusb context; handles partial
     * initialization.
     */
    void close() noexcept;
    libusb_context* context_ = nullptr;
    libusb_device_handle* handle_ = nullptr;
    bool claimed_ = false;
    unsigned connection_id_ = 0;
};


} // namespace opticbook4800

#endif // BACKEND_OPTICBOOK4800_USB_TRANSPORT_H
