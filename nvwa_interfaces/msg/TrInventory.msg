# Advisory visual inventory claim from the TR display.
# This is not proof of physical material presence or acquisition.
std_msgs/Header header
string camera_id
string tag_family
uint16 tag_id
uint8 reported_red_count
uint8 reported_blue_count
uint8 reported_top_count
uint8 reported_total_count
uint8 confirmations
bool valid
bool advisory_only
bool physical_inventory_verified
bool display_freshness_verified
string reason
