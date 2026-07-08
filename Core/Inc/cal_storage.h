#ifndef CAL_STORAGE_H
#define CAL_STORAGE_H

/* Interfaz de persistencia de la calibracion. La implementacion de
 * firmware (cal_storage_flash.c) escribe en el sector 7 de la flash,
 * reservado en el linker script; los tests de host la sustituyen por un
 * fake en RAM. calibracion.c solo depende de esta interfaz. */

#include <stdbool.h>
#include "calibracion.h"

/* Anade el registro en el siguiente hueco libre del sector (append: evita
 * el borrado de sector -- y su parada de CPU de ~1-2 s -- salvo tras
 * ~4096 calibraciones). Devuelve true si quedo escrito y verificado. */
bool CalStorage_Guardar(const Cal_Persist_t *r);

/* Recupera el ultimo registro valido (magic + checksum). Devuelve false
 * si no hay ninguno. */
bool CalStorage_Cargar(Cal_Persist_t *r);

#endif
