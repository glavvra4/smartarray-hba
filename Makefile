# Top-level build and test entry point for smartarray-hba.
# All Rust crates have zero external crates.io dependencies.

MIPSEL_OBJCOPY ?= mipsel-linux-gnu-objcopy
MIPSEL_STRIP   ?= mipsel-linux-gnu-strip
FW_OUT         := firmware/out
FW_TARGET      := mipsel-unknown-none
FW_BUILD_FLAGS := --release --target $(FW_TARGET) -Z build-std=core,compiler_builtins -Z build-std-features=compiler-builtins-mem
FW_RUSTFLAGS   := -Zunstable-options -Cpanic=immediate-abort
UEFI_TARGET    := x86_64-unknown-uefi
VERSION        ?= 0.3.0

.PHONY: help all tools firmware firmware-hba firmware-boot firmware-payload option-rom option-rom-legacy option-rom-uefi driver dkms release test test-rust test-driver test-option-rom lint fmt clean

help:
	@echo "Targets:"
	@echo "  make tools              Build host utilities (pm8011-fwtool, pm8011-vfio)"
	@echo "  make firmware           Build all MIPS32r2 bare-metal firmware binaries into $(FW_OUT)/"
	@echo "  make firmware-hba       Build pm8011-hba firmware ELF + stripped ELF"
	@echo "  make option-rom         Build Legacy BIOS + UEFI x64 Option ROMs and combined dist/pm8011-option-rom.bin"
	@echo "  make driver             Build Linux kernel module pm8011_hba.ko (WERROR=1 optional)"
	@echo "  make dkms               Build DKMS tarball and Debian .deb package into dist/"
	@echo "  make release            Build full release bundle + SHA256SUMS into dist/release-$(VERSION)/"
	@echo "  make test               Run all host unit tests (Rust workspaces + C ASan/UBSan tests)"
	@echo "  make lint               Run clippy (-D warnings) and rustfmt --check across all Rust crates"
	@echo "  make fmt                Format all Rust workspaces"
	@echo "  make clean              Remove build artifacts"

all: tools firmware option-rom driver

tools:
	cargo build --manifest-path tools/rust/Cargo.toml --release
	cargo build --manifest-path driver/vfio/Cargo.toml --release

firmware: firmware-hba firmware-boot firmware-payload

firmware-hba:
	mkdir -p $(FW_OUT)
	RUSTC_BOOTSTRAP=1 RUSTFLAGS="$(FW_RUSTFLAGS)" cargo build --manifest-path firmware/Cargo.toml -p pm8011-hba $(FW_BUILD_FLAGS)
	cp firmware/target/$(FW_TARGET)/release/pm8011-hba $(FW_OUT)/pm8011-hba.elf
	$(MIPSEL_STRIP) -o $(FW_OUT)/pm8011-hba.stripped.elf $(FW_OUT)/pm8011-hba.elf

firmware-boot:
	mkdir -p $(FW_OUT)
	RUSTC_BOOTSTRAP=1 RUSTFLAGS="$(FW_RUSTFLAGS)" cargo build --manifest-path firmware/Cargo.toml -p pm8011-boot $(FW_BUILD_FLAGS)
	cp firmware/target/$(FW_TARGET)/release/pm8011-boot $(FW_OUT)/pm8011-boot.elf
	$(MIPSEL_OBJCOPY) -O binary $(FW_OUT)/pm8011-boot.elf $(FW_OUT)/pm8011-boot.bin

firmware-payload:
	mkdir -p $(FW_OUT)
	RUSTC_BOOTSTRAP=1 RUSTFLAGS="$(FW_RUSTFLAGS)" cargo build --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload $(FW_BUILD_FLAGS)
	cp firmware/target/$(FW_TARGET)/release/pm8011-boot $(FW_OUT)/pm8011-payload.elf

option-rom-legacy:
	$(MAKE) -C option-rom/legacy all verify

option-rom-uefi:
	cargo build --manifest-path option-rom/uefi/Cargo.toml --release --target $(UEFI_TARGET)

option-rom: tools option-rom-legacy option-rom-uefi
	mkdir -p dist
	rm -f dist/pm8011-option-rom.bin
	./tools/rust/target/release/pm8011-fwtool build-option-rom \
		--legacy option-rom/legacy/pm8011-legacy.rom \
		--uefi option-rom/uefi/target/$(UEFI_TARGET)/release/pm8011-uefi.efi \
		dist/pm8011-option-rom.bin
	./tools/rust/target/release/pm8011-fwtool inspect-rom dist/pm8011-option-rom.bin

driver:
	$(MAKE) -C driver/linux modules

dkms:
	bash packaging/build-dkms.sh --version $(VERSION) --out dist

release:
	bash tools/scripts/build-release.sh --version $(VERSION) --out dist/release-$(VERSION)

test: test-rust test-driver test-option-rom

test-rust:
	cargo test --manifest-path tools/rust/Cargo.toml
	cargo test --manifest-path driver/protocol/Cargo.toml
	cargo test --manifest-path driver/vfio/Cargo.toml
	cargo test --manifest-path firmware/Cargo.toml
	cargo test --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload
	cargo test --manifest-path firmware/Cargo.toml -p pm8011-hba --features embedded-wcs

test-driver:
	$(MAKE) -C driver/linux test

test-option-rom:
	$(MAKE) -C option-rom/legacy test
	cargo test --manifest-path option-rom/uefi/Cargo.toml

lint:
	cargo fmt --manifest-path tools/rust/Cargo.toml --check
	cargo fmt --manifest-path driver/protocol/Cargo.toml --check
	cargo fmt --manifest-path driver/vfio/Cargo.toml --check
	cargo fmt --manifest-path firmware/Cargo.toml --check
	cargo fmt --manifest-path option-rom/uefi/Cargo.toml --check
	cargo clippy --manifest-path tools/rust/Cargo.toml --all-targets -- -D warnings
	cargo clippy --manifest-path driver/protocol/Cargo.toml --all-targets -- -D warnings
	cargo clippy --manifest-path driver/vfio/Cargo.toml --all-targets -- -D warnings
	cargo clippy --manifest-path firmware/Cargo.toml --all-targets -- -D warnings
	cargo clippy --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload --all-targets -- -D warnings
	cargo clippy --manifest-path firmware/Cargo.toml -p pm8011-hba --features embedded-wcs --all-targets -- -D warnings
	cargo clippy --manifest-path option-rom/uefi/Cargo.toml --all-targets -- -D warnings

fmt:
	cargo fmt --manifest-path tools/rust/Cargo.toml
	cargo fmt --manifest-path driver/protocol/Cargo.toml
	cargo fmt --manifest-path driver/vfio/Cargo.toml
	cargo fmt --manifest-path firmware/Cargo.toml
	cargo fmt --manifest-path option-rom/uefi/Cargo.toml

clean:
	cargo clean --manifest-path tools/rust/Cargo.toml
	cargo clean --manifest-path driver/protocol/Cargo.toml
	cargo clean --manifest-path driver/vfio/Cargo.toml
	cargo clean --manifest-path firmware/Cargo.toml
	cargo clean --manifest-path option-rom/uefi/Cargo.toml
	rm -rf $(FW_OUT) dist
	$(MAKE) -C driver/linux clean
	$(MAKE) -C option-rom/legacy clean
