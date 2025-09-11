#include "link.h"
#include "unity.h"
#include <stdbool.h>

static bool internal_handler_called = false;
static bool netif_handler_called = false;

static esp_err_t mock_internal_handler(link_payload_t *p) {
    internal_handler_called = true;
    return ESP_OK;
}

static esp_err_t mock_netif_handler(link_payload_t *p) {
    netif_handler_called = true;
    return ESP_OK;
}

static link_handlers_t original_handlers;

void link_test_setup(void) {
    original_handlers = link_handlers;
    link_handlers.internal_handler = mock_internal_handler;
    link_handlers.netif_handler = mock_netif_handler;
    internal_handler_called = false;
    netif_handler_called = false;
}

void link_test_teardown(void) {
    link_handlers = original_handlers;
}

TEST_CASE("Test process_link_payload with INTERNAL type", "[link]")
{
    link_test_setup();
    link_payload_t p;
    p.buffer_type = link_PAYLOAD_TYPE_INTERNAL;
    TEST_ASSERT_EQUAL(ESP_OK, process_link_payload(&p));
    TEST_ASSERT_TRUE(internal_handler_called);
    TEST_ASSERT_FALSE(netif_handler_called);
    link_test_teardown();
}

TEST_CASE("Test process_link_payload with INTERNAL_HEARTBEAT type", "[link]")
{
    link_test_setup();
    link_payload_t p;
    p.buffer_type = link_PAYLOAD_TYPE_INTERNAL_HEARTBEAT;
    TEST_ASSERT_EQUAL(ESP_OK, process_link_payload(&p));
    TEST_ASSERT_TRUE(internal_handler_called);
    TEST_ASSERT_FALSE(netif_handler_called);
    link_test_teardown();
}

TEST_CASE("Test process_link_payload with ESP_NETIF type", "[link]")
{
    link_test_setup();
    link_payload_t p;
    p.buffer_type = link_PAYLOAD_TYPE_ESP_NETIF;
    TEST_ASSERT_EQUAL(ESP_OK, process_link_payload(&p));
    TEST_ASSERT_FALSE(internal_handler_called);
    TEST_ASSERT_TRUE(netif_handler_called);
    link_test_teardown();
}

TEST_CASE("Test process_link_payload with unknown type", "[link]")
{
    link_test_setup();
    link_payload_t p;
    p.buffer_type = 99;  // Unknown type
    TEST_ASSERT_EQUAL(ESP_FAIL, process_link_payload(&p));
    TEST_ASSERT_FALSE(internal_handler_called);
    TEST_ASSERT_FALSE(netif_handler_called);
    link_test_teardown();
}