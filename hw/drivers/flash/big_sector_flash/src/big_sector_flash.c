/*
 * Licensed to the Apache Software Foundation (ASF) under one
 * or more contributor license agreements.  See the NOTICE file
 * distributed with this work for additional information
 * regarding copyright ownership.  The ASF licenses this file
 * to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance
 * with the License.  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing,
 * software distributed under the License is distributed on an
 * "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
 * KIND, either express or implied.  See the License for the
 * specific language governing permissions and limitations
 * under the License.
 */

/*
 * Flash device that reports big sectors (e.g. 128 kB) for a part of another
 * flash device with small sectors (e.g. 4 kB QSPI flash). MCUboot swap using
 * move or offset requires same sector layout in both slots, so slot 1 in
 * external flash can match slot 0 in internal flash.
 *
 * Addresses are the same as in underlying device, all accesses go through
 * hal_flash API of underlying device.
 */

#include <os/mynewt.h>
#include <hal/hal_flash.h>
#include <hal/hal_flash_int.h>
#include <hal/hal_bsp.h>

#define BSF_BASE_ID      MYNEWT_VAL(BIG_SECTOR_FLASH_BASE_ID)
#define BSF_ADDRESS      MYNEWT_VAL(BIG_SECTOR_FLASH_ADDRESS)
#define BSF_SECTOR_SIZE  MYNEWT_VAL(BIG_SECTOR_FLASH_SECTOR_SIZE)
#define BSF_SECTOR_COUNT MYNEWT_VAL(BIG_SECTOR_FLASH_SECTOR_COUNT)

static int
big_sector_flash_read(const struct hal_flash *dev, uint32_t address, void *dst,
                      uint32_t num_bytes)
{
    return hal_flash_read(BSF_BASE_ID, address, dst, num_bytes);
}

static int
big_sector_flash_write(const struct hal_flash *dev, uint32_t address,
                       const void *src, uint32_t num_bytes)
{
    return hal_flash_write(BSF_BASE_ID, address, src, num_bytes);
}

static int
big_sector_flash_erase_sector(const struct hal_flash *dev,
                              uint32_t sector_address)
{
    return hal_flash_erase(BSF_BASE_ID, sector_address, BSF_SECTOR_SIZE);
}

static int
big_sector_flash_erase(const struct hal_flash *dev, uint32_t address,
                       uint32_t num_bytes)
{
    return hal_flash_erase(BSF_BASE_ID, address, num_bytes);
}

static int
big_sector_flash_sector_info(const struct hal_flash *dev, int idx,
                             uint32_t *address, uint32_t *size)
{
    *address = BSF_ADDRESS + idx * BSF_SECTOR_SIZE;
    *size = BSF_SECTOR_SIZE;

    return 0;
}

static int big_sector_flash_init(const struct hal_flash *dev);

static const struct hal_flash_funcs big_sector_flash_funcs = {
    .hff_read = big_sector_flash_read,
    .hff_write = big_sector_flash_write,
    .hff_erase_sector = big_sector_flash_erase_sector,
    .hff_sector_info = big_sector_flash_sector_info,
    .hff_init = big_sector_flash_init,
    .hff_erase = big_sector_flash_erase,
};

/* hf_align and hf_erased_val are taken from underlying device in init */
static struct hal_flash big_sector_flash_dev = {
    .hf_itf = &big_sector_flash_funcs,
    .hf_base_addr = BSF_ADDRESS,
    .hf_size = BSF_SECTOR_SIZE * BSF_SECTOR_COUNT,
    .hf_sector_cnt = BSF_SECTOR_COUNT,
    .hf_align = 1,
    .hf_erased_val = 0xff,
};

static int
big_sector_flash_init(const struct hal_flash *dev)
{
    const struct hal_flash *base = hal_bsp_flash_dev(BSF_BASE_ID);

    /* Underlying device has lower id so it is initialized already */
    if (base == NULL || BSF_ADDRESS < base->hf_base_addr ||
        BSF_ADDRESS + dev->hf_size > base->hf_base_addr + base->hf_size) {
        return SYS_EINVAL;
    }
    big_sector_flash_dev.hf_align = base->hf_align;
    big_sector_flash_dev.hf_erased_val = base->hf_erased_val;

    return 0;
}

HAL_FLASH_DEV(big_sector_flash, MYNEWT_VAL(BIG_SECTOR_FLASH_ID),
              &big_sector_flash_dev);
