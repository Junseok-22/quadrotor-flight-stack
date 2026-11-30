#ifndef CLI_H
#define CLI_H
/* Command shell on the console: a task reads the DMA receive ring, echoes, edits a line
 * (backspace), and runs the command on Enter. "help" lists the commands. */
void cli_start(void);

#endif /* CLI_H */
