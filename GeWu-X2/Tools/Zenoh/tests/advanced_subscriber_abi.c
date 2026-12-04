#include <stddef.h>
#include <stdio.h>
#include <zenoh.h>

int main(void)
{
    printf("advanced_subscriber=%zu options=%zu history=%zu recovery=%zu timeout=%zu metadata=%zu\n",
        sizeof(ze_owned_advanced_subscriber_t), sizeof(ze_advanced_subscriber_options_t),
        offsetof(ze_advanced_subscriber_options_t, history),
        offsetof(ze_advanced_subscriber_options_t, recovery),
        offsetof(ze_advanced_subscriber_options_t, query_timeout_ms),
        offsetof(ze_advanced_subscriber_options_t, subscriber_detection_metadata));
    return !(sizeof(ze_owned_advanced_subscriber_t) == 176 &&
        sizeof(ze_advanced_subscriber_options_t) == 80 &&
        offsetof(ze_advanced_subscriber_options_t, history) == 8 &&
        offsetof(ze_advanced_subscriber_options_t, recovery) == 32 &&
        offsetof(ze_advanced_subscriber_options_t, query_timeout_ms) == 56 &&
        offsetof(ze_advanced_subscriber_options_t, subscriber_detection_metadata) == 72);
}
