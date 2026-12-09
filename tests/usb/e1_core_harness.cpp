// SPDX-License-Identifier: GPL-2.0-or-later

/** @file @brief Exercise the actual E1 decision and transport with a fake libusb. */
#include "../../sane/backend/opticbook4800/opticbook4800_scan_runtime.h"
#include <iostream>

using namespace opticbook4800;

int main()
{
    try {
        LibusbTransactions usb;
        TransactionsE1Link link(usb);
        e1core::ensure_e1_ready(link, std::cout);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
