#include <stdio.h>
#include <stdint.h>
#include <string.h>

#define UART_SOF                 ((uint8_t)0xAAU)
#define UART_MAX_PAYLOAD         ((uint8_t)16U)
#define UART_DEFAULT_TIMEOUT_MS  ((uint32_t)50U)
#define UART_FRAME_OK            1
#define UART_RECEIVING           0
#define UART_CHECKSUM_ERROR     (-1)
#define UART_TIMEOUT            (-2)

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

typedef enum
{
    PARSER_WAIT_SOF = 0,
    PARSER_RECEIVE_CMD,
    PARSER_RECEIVE_LEN,
    PARSER_RECEIVE_PAYLOAD,
    PARSER_RECEIVE_CHECKSUM
} ParserState;

typedef struct
{
    ParserState state;
    uint32_t timeout_ms;
    uint32_t last_byte_timestamp_ms;
    uint8_t command;
    uint8_t payload_length;
    uint8_t payload[UART_MAX_PAYLOAD];
    uint8_t payload_index;
    uint8_t checksum;
} UartParser;

static void parser_reset(UartParser *parser)
{
    parser->state = PARSER_WAIT_SOF;
    parser->payload_index = 0U;
    parser->checksum = 0U;
}

static void parser_init(UartParser *parser, uint32_t timeout_ms)
{
    (void)memset(parser, 0, sizeof(*parser));
    parser->timeout_ms = timeout_ms;
    parser_reset(parser);
}

/* Returns 1 for a valid frame, 0 while receiving, -1 for checksum error,
 * and -2 when an inter-byte timeout expires. */
static int uart_parser_feed(UartParser *parser,
                            uint8_t byte,
                            uint32_t timestamp_ms)
{
    /* Timeout must be checked before accepting the newly arrived byte. */
    if ((parser->state != PARSER_WAIT_SOF) &&
        (parser->timeout_ms != 0U) &&
        ((uint32_t)(timestamp_ms - parser->last_byte_timestamp_ms) >
         parser->timeout_ms))
    {
        parser_reset(parser);
        return UART_TIMEOUT;
    }

    switch (parser->state)
    {
        case PARSER_WAIT_SOF:
            if (byte == UART_SOF)
            {
                parser->state = PARSER_RECEIVE_CMD;
                parser->last_byte_timestamp_ms = timestamp_ms;
            }
            break;

        case PARSER_RECEIVE_CMD:
            parser->command = byte;
            parser->checksum = byte;
            parser->state = PARSER_RECEIVE_LEN;
            parser->last_byte_timestamp_ms = timestamp_ms;
            break;

        case PARSER_RECEIVE_LEN:
            if (byte > UART_MAX_PAYLOAD)
            {
                parser_reset(parser);
                return UART_CHECKSUM_ERROR;
            }
            parser->payload_length = byte;
            parser->checksum ^= byte;
            parser->payload_index = 0U;
            parser->state = (byte == 0U) ? PARSER_RECEIVE_CHECKSUM
                                        : PARSER_RECEIVE_PAYLOAD;
            parser->last_byte_timestamp_ms = timestamp_ms;
            break;

        case PARSER_RECEIVE_PAYLOAD:
            parser->payload[parser->payload_index] = byte;
            parser->checksum ^= byte;
            parser->payload_index++;
            if (parser->payload_index >= parser->payload_length)
            {
                parser->state = PARSER_RECEIVE_CHECKSUM;
            }
            parser->last_byte_timestamp_ms = timestamp_ms;
            break;

        case PARSER_RECEIVE_CHECKSUM:
            parser->last_byte_timestamp_ms = timestamp_ms;
            if (byte == parser->checksum)
            {
                parser->state = PARSER_WAIT_SOF;
                parser->payload_index = 0U;
                return UART_FRAME_OK;
            }
            parser_reset(parser);
            return UART_CHECKSUM_ERROR;

        default:
            parser_reset(parser);
            break;
    }

    return UART_RECEIVING;
}

static void print_frame(const UartParser *parser)
{
    uint8_t index;

    (void)printf("FRAME OK CMD=0x%02X LEN=%u PAYLOAD=[",
                 (unsigned int)parser->command,
                 (unsigned int)parser->payload_length);
    for (index = 0U; index < parser->payload_length; index++)
    {
        (void)printf("%s%02X", (index == 0U) ? "" : " ",
                     (unsigned int)parser->payload[index]);
    }
    (void)printf("]");
}

static void feed_bytes(UartParser *parser,
                       const uint8_t bytes[],
                       const uint32_t timestamps_ms[],
                       size_t count)
{
    size_t index;

    for (index = 0U; index < count; index++)
    {
        int result = uart_parser_feed(parser, bytes[index], timestamps_ms[index]);

        (void)printf("t=%3ums   byte=0x%02X   -> ",
                     (unsigned int)timestamps_ms[index],
                     (unsigned int)bytes[index]);

        if (result == UART_TIMEOUT)
        {
            uint32_t gap_ms = (uint32_t)(timestamps_ms[index] -
                                         parser->last_byte_timestamp_ms);
            /* parser_reset leaves the previous timestamp unchanged. */
            (void)printf("TIMEOUT (%ums gap > %ums) -- parser reset\n",
                         (unsigned int)gap_ms,
                         (unsigned int)parser->timeout_ms);

            /* Re-feed this same byte so it can be the next frame's SOF. */
            result = uart_parser_feed(parser, bytes[index], timestamps_ms[index]);
            (void)printf("t=%3ums   byte=0x%02X   -> ",
                         (unsigned int)timestamps_ms[index],
                         (unsigned int)bytes[index]);
        }

        if (result == UART_FRAME_OK)
        {
            print_frame(parser);
            (void)printf("\n");
            parser_reset(parser);
        }
        else if (result == UART_CHECKSUM_ERROR)
        {
            (void)printf("CHECKSUM ERROR -- parser reset\n");
        }
        else if (result == UART_RECEIVING)
        {
            if (parser->state == PARSER_WAIT_SOF)
            {
                (void)printf("waiting for SOF (byte discarded)\n");
            }
            else
            {
                (void)printf("receiving...\n");
            }
        }
    }
}

static void run_test(const char *title,
                     const uint8_t bytes[],
                     const uint32_t timestamps_ms[],
                     size_t count,
                     uint32_t timeout_ms)
{
    UartParser parser;

    (void)printf("\n%s\n", title);
    (void)printf("Timeout: %ums\n", (unsigned int)timeout_ms);
    parser_init(&parser, timeout_ms);
    feed_bytes(&parser, bytes, timestamps_ms, count);
}

int main(void)
{
    static const uint8_t test1_bytes[] =
        {0xAAU, 0x01U, 0x03U, 0x10U, 0x20U, 0x30U, 0x02U};
    static const uint32_t test1_times[] =
        {0U, 5U, 10U, 15U, 20U, 25U, 30U};

    static const uint8_t test2_bytes[] =
        {0xAAU, 0x01U, 0x03U, 0x10U, 0xAAU, 0x05U, 0x01U, 0x7FU, 0x7BU};
    static const uint32_t test2_times[] =
        {0U, 5U, 10U, 15U, 200U, 205U, 210U, 215U, 220U};

    static const uint8_t test3_bytes[] =
        {0xAAU, 0x03U, 0x01U, 0x55U, 0x57U,
         0xAAU, 0x04U, 0x02U, 0xAAU, 0xBBU, 0x17U};
    static const uint32_t test3_times[] =
        {0U, 5U, 10U, 15U, 20U, 25U, 30U, 35U, 40U, 45U, 50U};

    (void)printf("UART FRAME PARSER - EMBEDDED C ASSIGNMENT\n");
    run_test("TEST 1 -- Clean Valid Frame",
             test1_bytes, test1_times, ARRAY_SIZE(test1_bytes),
             UART_DEFAULT_TIMEOUT_MS);
    run_test("TEST 2 -- Timeout Mid-Frame, Then Recovery",
             test2_bytes, test2_times, ARRAY_SIZE(test2_bytes),
             UART_DEFAULT_TIMEOUT_MS);
    run_test("TEST 3 -- Two Valid Frames Back-to-Back",
             test3_bytes, test3_times, ARRAY_SIZE(test3_bytes),
             UART_DEFAULT_TIMEOUT_MS);

    (void)printf("\nTEST 4 -- Timeout Disabled (same stream as Test 2)\n");
    (void)printf("Timeout disabled: 0ms; no timeout should occur.\n");
    {
        UartParser parser;
        parser_init(&parser, 0U);
        feed_bytes(&parser, test2_bytes, test2_times, ARRAY_SIZE(test2_bytes));
    }

    return 0;
}
