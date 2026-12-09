/*

     _                           _____          _             
    / \   ___ _   _ _ __   ___  |  ___|   _ ___(_) ___  _ __  
   / _ \ / __| | | | '_ \ / __| | |_ | | | / __| |/ _ \| '_ \ 
  / ___ \\__ \ |_| | | | | (__  |  _|| |_| \__ \ | (_) | | | |
 /_/   \_\___/\__, |_| |_|\___| |_|   \__,_|___/_|\___/|_| |_|
              |___/                                           

# Creation date: 2026-12-09T16:36:17.281+0100
# NOTICE: MADS Version 3.0.0
*/

// Mandatory included headers
#include <filter.hpp>
#include <nlohmann/json.hpp>
#include <pugg/Kernel.h>

// other includes as needed here

// Define the name of the plugin
#ifndef PLUGIN_NAME
#define PLUGIN_NAME "async_fusion"
#endif

// Load the namespaces
using namespace std;
using json = nlohmann::json;


// Plugin class. 
class Async_fusionPlugin : public Filter<json, json> {

public:
  using Filter::Filter; // inherit constructors

  string kind() override { return PLUGIN_NAME; } //used by the plugin loader

  /*
  Parameters: 
  - input message payload
  - topic of the message
  - binary data (e.g. images) unuseful for this plugin
  */
  return_type load_data(json const &input, string topic = "", vector<unsigned char> const *blob = nullptr) override {


    
    return return_type::success;
  }

  /*
  Parameters:
  - empty output variable (the one that is published by the filter)
  - binary data (e.g. images) unuseful for this plugin
  */
  return_type process(json &out, vector<unsigned char> *blob = nullptr) override {
    out.clear();


    if (!_agent_id.empty()) out["agent_id"] = _agent_id;
    return return_type::success;
  }

  /*
  Called once at startup
  Parameters:
  - sections from mads.ini, agent_name, agent_id 
  */
  void set_params(const json &params) override {
    // Call the parent class method to set the common parameters 
    Filter::set_params(params);

    // provide sensible defaults for the parameters by setting e.g.
    _params["some_field"] = "default_value";
    // more here...

    // then merge the defaults with the actually provided parameters
    // params needs to be cast to json
    _params.merge_patch(params);
      
  }

  // Implement this method if you want to provide additional information at the startup
  map<string, string> info() override { 
    // return a map of strings with additional information about the plugin
    // it is used to print the information about the plugin when it is loaded
    // by the agent
    
    return {};
    
  };

private:
  // Define the fields that are used to store internal resources
  
};


/*
  ____  _             _             _      _
 |  _ \| |_   _  __ _(_)_ __     __| |_ __(_)_   _____ _ __
 | |_) | | | | |/ _` | | '_ \   / _` | '__| \ \ / / _ \ '__|
 |  __/| | |_| | (_| | | | | | | (_| | |  | |\ V /  __/ |
 |_|   |_|\__,_|\__, |_|_| |_|  \__,_|_|  |_| \_/ \___|_|
                |___/
Enable the class as plugin
*/
MADS_REGISTER_PLUGINS(Async_fusionPlugin);


/*
                  _       
  _ __ ___   __ _(_)_ __  
 | '_ ` _ \ / _` | | '_ \ 
 | | | | | | (_| | | | | |
 |_| |_| |_|\__,_|_|_| |_|
                          
*/

int main(int argc, char const *argv[])
{
  Async_fusionPlugin plugin;
  json params;
  json input, output;

  // Set example values to params
  params["test"] = "value";

  // Set the parameters
  plugin.set_params(params);

  // Set input data
  input["data"] = {
    {"AX", 1},
    {"AY", 2},
    {"AZ", 3}
  };

  // Set input data
  plugin.load_data(input);
  cout << "Input: " << input.dump(2) << endl;

  // Process data
  plugin.process(output);
  cout << "Output: " << output.dump(2) << endl;


  return 0;
}

