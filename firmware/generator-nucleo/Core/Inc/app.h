/**
 * app.h - the application. main.c only calls these two functions.
 */
#ifndef APP_H
#define APP_H

void app_init(void);   /* once, after all MX_..._Init() calls       */
void app_poll(void);   /* as often as possible, inside while(1)     */

#endif /* APP_H */
