<p align="center">
  <img src="assets/repo-logo.svg" alt="samsung-s3c6410-android.1.0 logo" width="100%">
</p>

# samsung-s3c6410-android.1.0

samsung-s3c6410-android.1.0 (2.6.24 base)

## 개요

**Samsung S3C6410** 기반 Android 1.0(리눅스 2.6.24 기반) 커널 소스 트리입니다.
최상위 `Makefile` 의 버전은 `2.6.24.bet-21-26-lgs-android` 이며, Samsung SMDK 보드(S3C24xx / S3C64xx) 지원 코드와
초기 Android 커널 드라이버(`drivers/android/`: binder, logger, alarm, power, ram_console, timed_gpio)를 포함합니다.
기존 커널 릴리스 노트는 `README` 파일에 그대로 보관되어 있습니다.

- **주요 언어**: C
- **주제**: `android`, `linux-kernel`, `s3c6410`, `samsung`
- **참고**: <http://code.google.com/p/android-group-korea/>

## 디렉터리 구조 (주요 항목)

```
samsung-s3c6410-android.1.0/
├── Makefile, Kbuild                     # 커널 최상위 빌드 파일 (2.6.24)
├── arch/arm/
│   ├── mach-s3c6410/                    # S3C6410 SoC / SMDK6410 보드 (mach-smdk6410.c 등)
│   ├── mach-s3c2400 ... mach-s3c2450, mach-s3c6400  # 기타 Samsung SoC
│   ├── plat-s3c/, plat-s3c64xx/, plat-s3c24xx/, plat-s5pc1xx/
│   └── configs/
│       ├── smdk6410mtd_android.081213   # Android용 SMDK6410 (MTD) 설정
│       ├── smdk6410mtd_defconfig, smdk6410nfs_defconfig,
│       │   smdk6410onenand_defconfig, smdk6410ramdisk_defconfig
│       └── smdk24xx/64xx 기타 defconfig
├── drivers/android/                     # Android 드라이버 (binder, logger, alarm, power, ...)
├── include/linux/android_aid.h
├── Documentation/, drivers/, fs/, mm/, net/, ...  # 표준 커널 서브시스템
└── README                               # 업스트림 커널 README
```

## 요구 사항

- Linux 빌드 호스트, `make`
- ARM(arm1176) 크로스 컴파일러. 최상위 `Makefile` 에 `ARCH := arm`, `CROSS_COMPILE := arm-android-linux-gnueabi-` 가
  고정되어 있으므로, 이 접두어의 툴체인이 `PATH` 에 있거나 make 명령행에서 `CROSS_COMPILE=` 을 덮어써야 합니다.
  (`Makefile` 주석에 당시 사용한 Kandroid 툴체인 정보가 있습니다.)

## 빌드

```bash
# Android용 SMDK6410 설정 사용
cp arch/arm/configs/smdk6410mtd_android.081213 .config
make oldconfig
make zImage

# 또는 일반 SMDK6410 defconfig
make smdk6410mtd_defconfig
make zImage

# 다른 툴체인을 쓸 때
make CROSS_COMPILE=<toolchain-prefix>- zImage
```

- 커널 이미지: `arch/arm/boot/zImage`
- 정리: `make clean` / `make mrproper`

## 설정

- make 변수: `ARCH`, `CROSS_COMPILE` (최상위 `Makefile` 에 기본값 고정)
- 보드/저장장치 구성은 `smdk6410{mtd,nfs,onenand,ramdisk}_defconfig` 와 `smdk6410mtd_android.081213` 중에서 선택

## 테스트

별도의 테스트는 없습니다. 빌드한 `zImage` 를 SMDK6410 보드에 올려 부팅을 확인합니다.

## 라이선스

GPL-2.0 (`COPYING`).
