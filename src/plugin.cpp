#include "plugin.hpp"

Plugin* pluginInstance = nullptr;

void init(Plugin* plugin) {
    pluginInstance = plugin;
    plugin->addModel(modelMS20);
}
