//! Safe Rust wrapper for the W6100 Ethernet controller on ESP32 via ESP-IDF.
//!
//! This crate provides a safe Rust API for the Wiznet W6100, a hardwired
//! TCP/IP Ethernet controller with IPv4/IPv6 dual-stack support.
//!
//! # Usage
//!
//! This crate is designed to work with the `esp-idf-svc` ecosystem.
//!
//! ## Required Configuration
//!
//! ### 1. Add the crate and build dependency
//!
//! ```sh
//! cargo add w6100-rs
//! cargo add --build embuild
//! ```
//!
//! ### 2. Set `ESP_IDF_SYS_ROOT_CRATE` in `.cargo/config.toml`
//!
//! The `ESP_IDF_SYS_ROOT_CRATE` environment variable must be set so that
//! `esp-idf-sys` can discover the extra component configuration from this
//! crate.
//!
//! Add to your project's `.cargo/config.toml`:
//!
//! ```toml
//! [env]
//! ESP_IDF_SYS_ROOT_CRATE = "your-firmware-crate-name"
//! ```
//!
//! ### 3. Add `embuild::espidf::sysenv::output()` to your `build.rs`
//!
//! ```ignore
//! fn main() {
//!     embuild::espidf::sysenv::output();
//! }
//! ```
//!
//! # Example
//!
//! ```ignore
//! use w6100_rs::{W6100Driver, W6100EventSource};
//! use esp_idf_svc::eventloop::EspSystemEventLoop;
//! use esp_idf_svc::hal::prelude::*;
//! use esp_idf_svc::hal::spi::{Dma, SpiDriver, SpiDriverConfig};
//! use esp_idf_svc::hal::units::Hertz;
//!
//! let peripherals = Peripherals::take()?;
//! let sysloop = EspSystemEventLoop::take()?;
//!
//! // DMA buffer of 4KB is sufficient for typical frame-by-frame transfers.
//! // Increase up to 16KB to match W6100's full buffer for higher throughput.
//! let spi_config = SpiDriverConfig::default().dma(Dma::Auto(4096));
//! let spi = SpiDriver::new(
//!     peripherals.spi2,
//!     peripherals.pins.gpio12,  // SCLK
//!     peripherals.pins.gpio11,  // MOSI
//!     Some(peripherals.pins.gpio13),  // MISO
//!     &spi_config,
//! )?;
//!
//! let eth = W6100Driver::create_eth_driver(
//!     &spi,
//!     W6100EventSource::Interrupt(peripherals.pins.gpio14),
//!     peripherals.pins.gpio10,  // CS
//!     Some(peripherals.pins.gpio21),  // RST
//!     Hertz::MHz(33),
//!     None,  // MAC address (None = use ESP32 eFuse MAC)
//!     sysloop,
//! )?;
//! ```

use esp_idf_svc::eth::{EthDriver, RawEth};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::gpio::{self, InputPin, OutputPin};
use esp_idf_svc::hal::peripheral::Peripheral;
use esp_idf_svc::hal::spi::SpiDriver;
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::{esp_eth_mac_t, esp_eth_phy_t, EspError, ESP_FAIL};

/// Raw bindings from the W6100 C component.
///
/// This module re-exports the generated bindings from esp-idf-sys.
pub mod sys {
    pub use esp_idf_svc::sys::w6100::*;
}

/// Event source configuration for W6100.
///
/// Determines how the driver receives notifications about incoming packets.
pub enum W6100EventSource<P: Peripheral<P: InputPin>> {
    /// Poll for incoming packets at a fixed interval.
    ///
    /// Useful when the interrupt pin is not connected.
    /// The value is the polling period in milliseconds.
    Polling(u32),

    /// Use interrupt-driven packet notifications.
    ///
    /// More efficient than polling as the CPU only wakes when packets arrive.
    /// The value is the GPIO pin connected to the W6100 INT pin.
    Interrupt(P),
}

/// W6100 Ethernet driver builder.
///
/// This struct provides methods to create an `EthDriver` for the W6100 chip.
pub struct W6100Driver;

impl W6100Driver {
    /// Create a new W6100 Ethernet driver.
    ///
    /// # Arguments
    ///
    /// * `spi` - Reference to an initialized SPI driver
    /// * `event_source` - Event source configuration (interrupt or polling)
    /// * `cs` - Chip select GPIO pin
    /// * `rst` - Optional reset GPIO pin
    /// * `baudrate` - SPI clock frequency
    /// * `mac_addr` - Optional MAC address (None = use ESP32 eFuse MAC)
    /// * `sysloop` - System event loop
    ///
    /// # Errors
    ///
    /// Returns an error if:
    /// - The GPIO ISR service cannot be enabled (when using interrupt mode)
    /// - The W6100 MAC or PHY initialization fails
    /// - The underlying `EthDriver` creation fails
    ///
    /// # Panics
    ///
    /// Panics if `baudrate` exceeds `i32::MAX` (2.147 GHz).
    pub fn create_eth_driver<'d>(
        spi: &'d SpiDriver<'d>,
        event_source: W6100EventSource<impl Peripheral<P = impl InputPin> + 'd>,
        cs: impl Peripheral<P = impl OutputPin> + 'd,
        rst: Option<impl Peripheral<P = impl OutputPin> + 'd>,
        baudrate: Hertz,
        mac_addr: Option<&[u8; 6]>,
        sysloop: EspSystemEventLoop,
    ) -> Result<EthDriver<'d, RawEth>, EspError> {
        esp_idf_svc::hal::into_ref!(cs);

        let (int_gpio_num, poll_period_ms) = match event_source {
            W6100EventSource::Polling(period_ms) => (-1, period_ms),
            W6100EventSource::Interrupt(pin) => {
                gpio::enable_isr_service()?;
                esp_idf_svc::hal::into_ref!(pin);
                (pin.pin(), 0)
            }
        };

        let rst_pin = rst.map(|p| {
            esp_idf_svc::hal::into_ref!(p);
            p.pin()
        });

        // SPI device configuration
        let mut spi_devcfg = sys::spi_device_interface_config_t {
            mode: 0,
            clock_speed_hz: i32::try_from(baudrate.0).expect("baudrate exceeds i32::MAX"),
            spics_io_num: cs.pin(),
            queue_size: 20,
            ..Default::default()
        };

        // W6100 MAC configuration
        let w6100_cfg = sys::eth_w6100_config_t {
            int_gpio_num,
            poll_period_ms,
            spi_host_id: spi.host(),
            spi_devcfg: &raw mut spi_devcfg,
            custom_spi_driver: sys::eth_spi_custom_driver_config_t::default(),
        };

        // MAC configuration
        let mac_cfg = sys::eth_mac_config_t {
            sw_reset_timeout_ms: 100,
            rx_task_stack_size: 4096,
            rx_task_prio: 15,
            flags: 0,
        };

        // Create MAC instance
        let mac = unsafe { sys::esp_eth_mac_new_w6100(&raw const w6100_cfg, &raw const mac_cfg) };
        if mac.is_null() {
            return Err(EspError::from_infallible::<ESP_FAIL>());
        }

        // PHY configuration
        // Note: phy_addr is not used by the W6100 (integrated MAC+PHY), but required by the API
        let phy_cfg = sys::eth_phy_config_t {
            phy_addr: -1, // ESP_ETH_PHY_ADDR_AUTO
            reset_gpio_num: rst_pin.unwrap_or(-1),
            reset_timeout_ms: 100,
            autonego_timeout_ms: 4000,
        };

        // Create PHY instance
        let phy = unsafe { sys::esp_eth_phy_new_w6100(&raw const phy_cfg) };
        if phy.is_null() {
            // Clean up MAC on failure
            unsafe {
                if let Some(del) = (*mac).del {
                    del(mac);
                }
            }
            return Err(EspError::from_infallible::<ESP_FAIL>());
        }

        // Create EthDriver from raw MAC/PHY
        // Cast to top-level esp_idf_svc::sys types (they're the same C types)
        unsafe {
            EthDriver::<RawEth>::wrap_raw(
                mac.cast::<esp_eth_mac_t>(),
                phy.cast::<esp_eth_phy_t>(),
                mac_addr,
                sysloop,
            )
        }
    }
}
