#pragma once

void ultrasonicInit();
void ultrasonicService();
bool ultrasonicCanStartMotion();
bool ultrasonicStopLatched();
bool ultrasonicAcknowledgeStop();
void ultrasonicSetDisplay(bool enabled);
