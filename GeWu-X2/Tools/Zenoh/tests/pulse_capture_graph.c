/* Inspect real Pulse capture streams; this tool does not alter audio routing. */
#include <pulse/pulseaudio.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

static int ready;
static int finished;
static int first;

static void string_json(const char *value)
{
    putchar('"');
    if (value)
        for (; *value; ++value)
        {
            if (*value == '"' || *value == '\\') putchar('\\');
            if ((unsigned char)*value >= 32) putchar(*value);
        }
    putchar('"');
}

static void state_changed(pa_context *context, void *unused)
{
    (void)unused;
    pa_context_state_t state = pa_context_get_state(context);
    if (state == PA_CONTEXT_READY) ready = 1;
    if (state == PA_CONTEXT_FAILED || state == PA_CONTEXT_TERMINATED) ready = -1;
}

static void source_info(pa_context *context, const pa_source_info *info, int end, void *unused)
{
    (void)context;
    (void)unused;
    if (end) { finished = end > 0 ? 1 : -1; return; }
    if (!first) putchar(',');
    first = 0;
    printf("{\"index\":%u,\"name\":", info->index);
    string_json(info->name);
    printf(",\"description\":");
    string_json(info->description);
    printf(",\"rate\":%u,\"channels\":%u}", info->sample_spec.rate, info->sample_spec.channels);
}

static void capture_info(pa_context *context, const pa_source_output_info *info, int end, void *unused)
{
    (void)context;
    (void)unused;
    if (end) { finished = end > 0 ? 1 : -1; return; }
    if (!first) putchar(',');
    first = 0;
    printf("{\"index\":%u,\"source_index\":%u,\"name\":", info->index, info->source);
    string_json(info->name);
    printf(",\"process_id\":");
    string_json(pa_proplist_gets(info->proplist, PA_PROP_APPLICATION_PROCESS_ID));
    printf(",\"application\":");
    string_json(pa_proplist_gets(info->proplist, PA_PROP_APPLICATION_NAME));
    printf(",\"rate\":%u,\"channels\":%u}", info->sample_spec.rate, info->sample_spec.channels);
}

static int until(pa_mainloop *loop, int *condition)
{
    time_t deadline = time(NULL) + 10;
    while (!*condition && time(NULL) < deadline)
    {
        int result;
        if (pa_mainloop_iterate(loop, 0, &result) < 0) return 0;
        usleep(10000);
    }
    return *condition > 0;
}

int main(void)
{
    pa_mainloop *loop = pa_mainloop_new();
    pa_context *context = pa_context_new(pa_mainloop_get_api(loop), "AIMDK capture graph");
    pa_context_set_state_callback(context, state_changed, NULL);
    if (pa_context_connect(context, NULL, PA_CONTEXT_NOFLAGS, NULL) < 0 || !until(loop, &ready))
    {
        fprintf(stderr, "Pulse connection failed: %s\n", pa_strerror(pa_context_errno(context)));
        return 1;
    }
    printf("{\"pulse_version\":");
    string_json(pa_get_library_version());
    printf(",\"sources\":[");
    first = 1;
    pa_operation *operation = pa_context_get_source_info_list(context, source_info, NULL);
    if (!operation || !until(loop, &finished)) return 1;
    pa_operation_unref(operation);
    printf("],\"capture_streams\":[");
    first = 1;
    finished = 0;
    operation = pa_context_get_source_output_info_list(context, capture_info, NULL);
    if (!operation || !until(loop, &finished)) return 1;
    pa_operation_unref(operation);
    printf("]}\n");
    pa_context_disconnect(context);
    pa_context_unref(context);
    pa_mainloop_free(loop);
    return 0;
}
