// Host test: GestureType (main/data_types.h) matches the spell list.
//
// Why: the model's class order comes from "order" in collector/static/spells.json
// (training reads it), and the firmware names each class with
// gesture_type_to_string(). If the two drift apart, the wand sends the wrong
// spell to Home Assistant, with nothing else to show it.

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "data_types.h"

#ifndef SPELLS_JSON
#error "SPELLS_JSON must name collector/static/spells.json"
#endif

// The strings in the JSON array that follows "key": (spells.json is ours, so
// a small scan is enough; no JSON library needed).
static std::vector<std::string> json_string_array(const std::string &text, const std::string &key)
{
    std::vector<std::string> out;
    size_t pos = text.find("\"" + key + "\"");
    if (pos == std::string::npos)
        return out;
    pos = text.find('[', pos);
    const size_t end = text.find(']', pos);
    while (pos != std::string::npos && pos < end)
    {
        const size_t open = text.find('"', pos);
        if (open == std::string::npos || open > end)
            break;
        const size_t close = text.find('"', open + 1);
        out.push_back(text.substr(open + 1, close - open - 1));
        pos = close + 1;
    }
    return out;
}

int main()
{
    std::ifstream f(SPELLS_JSON);
    if (!f)
    {
        fprintf(stderr, "FAIL: cannot open %s\n", SPELLS_JSON);
        return 1;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    const std::vector<std::string> order = json_string_array(ss.str(), "order");

    int failures = 0;
    if ((int)order.size() != GESTURE_COUNT - 1)
    {
        fprintf(stderr, "FAIL [count]: spells.json lists %d spells, GestureType has %d\n",
                (int)order.size(), GESTURE_COUNT - 1);
        failures++;
    }
    for (int i = 1; i < GESTURE_COUNT && i - 1 < (int)order.size(); i++)
    {
        const char *name = gesture_type_to_string((GestureType)i);
        if (order[i - 1] != name)
        {
            fprintf(stderr, "FAIL [class %d]: spells.json says %s, firmware says %s\n", i,
                    order[i - 1].c_str(), name);
            failures++;
        }
    }
    if (failures == 0)
        printf("PASS [spell_list]: %d spells match spells.json\n", GESTURE_COUNT - 1);
    return failures ? 1 : 0;
}
