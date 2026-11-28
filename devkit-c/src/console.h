#pragma once

// Line-based serial command console (115200 baud, CR or LF terminated).
namespace Console {

void printHelp();
void poll();  // reads and executes complete lines; call every loop

}  // namespace Console
