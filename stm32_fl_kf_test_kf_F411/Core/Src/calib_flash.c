/**
  * @file    calib_flash.c
  * @brief   Flash persistence for the boot-time calibration record -
  *          see calib_flash.h and cal_poll() in mobility_peripherals.c.
  */
#include "calib_flash.h"
#include "main.h"
#include <string.h>
#include <stddef.h>

/* Plain bit-loop CRC32 (polynomial 0xEDB88320, the standard
 * zlib/Ethernet one) - no lookup table needed at this data size (18
 * words, computed once per explicit calibration event, never in a hot
 * path). */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len){
	crc = ~crc;
	for (uint32_t i = 0; i < len; i++){
		crc ^= data[i];
		for (int b = 0; b < 8; b++){
			uint32_t mask = -(int32_t)(crc & 1u);
			crc = (crc >> 1) ^ (0xEDB88320u & mask);
		}
	}
	return ~crc;
}

// CRC covers every field EXCEPT crc32 itself, which sits last in the struct.
static uint32_t calib_record_crc(const CalibFlashRecord *rec){
	return crc32_update(0, (const uint8_t *)rec, (uint32_t)offsetof(CalibFlashRecord, crc32));
}

bool calib_flash_load(CalibFlashRecord *out){
	const CalibFlashRecord *flash_rec = (const CalibFlashRecord *)CALIB_FLASH_ADDR;
	memcpy(out, flash_rec, sizeof(CalibFlashRecord));
	if (out->magic != CALIB_FLASH_MAGIC) return false;
	if (out->version != CALIB_FLASH_VERSION) return false;
	if (out->harmonic_order != CAL_HARMONIC_ORDER) return false;
	if (calib_record_crc(out) != out->crc32) return false;
	return true;
}

bool calib_flash_save(const CalibFlashRecord *rec_in){
	CalibFlashRecord rec = *rec_in;
	rec.magic = CALIB_FLASH_MAGIC;
	rec.version = CALIB_FLASH_VERSION;
	rec.harmonic_order = CAL_HARMONIC_ORDER;
	rec.crc32 = calib_record_crc(&rec);

	if (HAL_FLASH_Unlock() != HAL_OK) return false;

	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
	                        FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

	FLASH_EraseInitTypeDef erase = {0};
	erase.TypeErase = FLASH_TYPEERASE_SECTORS;
	erase.Sector = FLASH_SECTOR_7;
	erase.NbSectors = 1;
	erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
	uint32_t sector_error = 0;
	if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK){
		HAL_FLASH_Lock();
		return false;
	}

	const uint32_t *words = (const uint32_t *)&rec;
	uint32_t num_words = sizeof(CalibFlashRecord) / sizeof(uint32_t);
	bool ok = true;
	for (uint32_t i = 0; i < num_words; i++){
		uint32_t addr = CALIB_FLASH_ADDR + i * (uint32_t)sizeof(uint32_t);
		if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, words[i]) != HAL_OK){
			ok = false;
			break;
		}
	}
	HAL_FLASH_Lock();
	if (!ok) return false;

	// Read back + validate - catches a write that silently didn't take (e.g. a worn-out sector).
	CalibFlashRecord verify;
	return calib_flash_load(&verify) && memcmp(&verify, &rec, sizeof(CalibFlashRecord)) == 0;
}
