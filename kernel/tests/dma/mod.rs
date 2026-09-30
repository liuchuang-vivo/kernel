// Copyright (c) 2025 vivo Mobile Communication Co., Ltd.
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

#[cfg(all(dma_controller, enable_vfs))]
pub(crate) mod test_dma;
#[cfg(soc_esp32c6)]
pub(crate) mod test_gdma_unit;
#[cfg(soc_esp32c6)]
pub(crate) mod test_gdma_m2m;
#[cfg(soc_esp32c6)]
pub(crate) mod test_gdma_irq;
#[cfg(soc_esp32c6)]
pub(crate) mod test_gdma_ctrl;
