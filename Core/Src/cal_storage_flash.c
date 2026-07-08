#include "cal_storage.h"
#include "main.h"
#include <string.h>

/* Persistencia en el sector 7 de la flash (128 KB en 0x080E0000), reservado
 * en STM32H733XG_FLASH.ld (region FLASH recortada a 896 KB).
 *
 * Los registros de 32 B (= 1 palabra de flash del H733) se APPENDEAN en el
 * siguiente hueco libre en vez de borrar el sector en cada guardado: el H733
 * tiene un solo banco, y borrar un sector para la CPU (~1-2 s) mientras
 * ejecuta del mismo banco -- con el IWDG de ~2 s armado, un borrado lento
 * provocaria un reset. Con append solo se borra tras ~4096 calibraciones.
 *
 * Riesgo residual documentado: un corte de alimentacion exactamente durante
 * la programacion de un registro (~100 us) puede dejar una palabra con ECC
 * invalido; su lectura en el siguiente arranque levantaria un fallo de bus.
 * No se mitiga aqui (requeriria el IRQ de ECC de flash). */

#define CAL_FLASH_BASE  0x080E0000u
#define CAL_FLASH_SIZE  0x20000u
#define CAL_SLOT_SIZE   32u
#define CAL_NUM_SLOTS   (CAL_FLASH_SIZE / CAL_SLOT_SIZE)

static inline void iwdg_refresh(void) { IWDG1->KR = 0x0000AAAAu; }

static const Cal_Persist_t *slot(uint32_t i) {
  return (const Cal_Persist_t *)(CAL_FLASH_BASE + i * CAL_SLOT_SIZE);
}

static bool slot_blanco(uint32_t i) {
  const uint32_t *w = (const uint32_t *)slot(i);
  for (unsigned j = 0; j < CAL_SLOT_SIZE / 4u; j++) {
    if (w[j] != 0xFFFFFFFFu) return false;
  }
  return true;
}

bool CalStorage_Cargar(Cal_Persist_t *r) {
  /* Los registros se escriben secuencialmente: el ultimo valido antes del
   * primer hueco en blanco es la calibracion vigente. */
  bool encontrado = false;
  for (uint32_t i = 0; i < CAL_NUM_SLOTS; i++) {
    if (slot_blanco(i)) break;
    if (Cal_RegistroValido(slot(i))) {
      memcpy(r, slot(i), sizeof(*r));
      encontrado = true;
    }
  }
  return encontrado;
}

static bool sector_borrar(void) {
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_con_error = 0;
  erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
  erase.Banks        = FLASH_BANK_1;
  erase.Sector       = FLASH_SECTOR_7;
  erase.NbSectors    = 1;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  /* El borrado detiene la CPU (ejecucion y borrado en el mismo banco):
   * refrescar el IWDG justo antes da el margen completo de ~2 s. */
  iwdg_refresh();
  HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_con_error);
  iwdg_refresh();
  return st == HAL_OK;
}

bool CalStorage_Guardar(const Cal_Persist_t *r) {
  uint32_t libre = CAL_NUM_SLOTS;
  for (uint32_t i = 0; i < CAL_NUM_SLOTS; i++) {
    if (slot_blanco(i)) { libre = i; break; }
  }

  if (HAL_FLASH_Unlock() != HAL_OK) return false;

  bool ok = true;
  if (libre == CAL_NUM_SLOTS) {
    ok = sector_borrar();
    libre = 0;
  }

  if (ok) {
    /* Copia alineada a palabra: HAL_FLASH_Program lee 8 x uint32_t. */
    uint32_t palabras[CAL_SLOT_SIZE / 4u];
    memcpy(palabras, r, sizeof(palabras));
    iwdg_refresh();
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                           CAL_FLASH_BASE + libre * CAL_SLOT_SIZE,
                           (uint32_t)palabras) == HAL_OK;
  }

  HAL_FLASH_Lock();

  return ok && memcmp(slot(libre), r, sizeof(*r)) == 0;
}
