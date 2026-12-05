#pragma once
#include "config_pages.h"
#include "statuses.h"
bool fuelFilmSelected(const config2 &page2, const statuses &current);
uint32_t applyFuelFilm(uint32_t fuelUs, const config2 &page2, const config10 &page10, const statuses &current);
void resetFuelFilm();
extern uint8_t filmCorrectionLive, filmPoolLive, filmTauLive;
