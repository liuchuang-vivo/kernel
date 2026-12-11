// Copyright (c) 2026 vivo Mobile Communication Co., Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//       http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#![no_std]
#![no_main]

// Keep the kernel crate in the link. The linker entry is forced to `_start` in
// BUILD.gn, which is provided by `blueos` when `use_kernel_boot` is enabled.
extern crate blueos;

#[global_allocator]
static ALLOCATOR: blueos::allocator::KernelAllocator = blueos::allocator::KernelAllocator;

#[panic_handler]
fn oops(info: &core::panic::PanicInfo) -> ! {
    //let _guard = DisableInterruptGuard::new();
    #[cfg(not(use_defmt))]
    {
        semihosting::println!("{}", info);
        semihosting::println!("Oops: {}", info.message());
        let mem_info = blueos::allocator::memory_info();
        semihosting::println!(
            "Memory: total={} used={} max={}",
            mem_info.total,
            mem_info.used,
            mem_info.max_used
        );
    }

    #[cfg(use_defmt)]
    {
        defmt::error!("{}", defmt::Display2Format(info));
        defmt::error!("Oops: {}", defmt::Display2Format(&info.message()));
        let mem_info = blueos::allocator::memory_info();
        defmt::error!(
            "Memory: total={} used={} max={}",
            mem_info.total,
            mem_info.used,
            mem_info.max_used
        );
    }
    loop {}
}

// fn panic(_info: &core::panic::PanicInfo) -> ! {
//     loop {
//         core::hint::spin_loop();
//     }
// }
