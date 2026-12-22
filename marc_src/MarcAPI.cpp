#include "MarcAPI.hpp"
#include "ErrorState.hpp"
#include "Logger.hpp"
#include "DllNotifier.hpp"
//#ifdef USE_WX
    //#include "GUI/GUI.hpp"
//#endif
#include <chrono>
#include <sstream>
using namespace Marc;

// Removed duplicate implementations of methods in the file
// Corrected indentation for the entire file
Marc::MarcAPI::~MarcAPI()
{
}
MarcErrorCode MarcAPI::setModels(const std::vector<InternalModel>& models)
{
    try {
        m_models = models;  // Safe deep copy of vector
        this->model_paths.clear(); // Prevent unbounded path accumulation across repeated setModels() calls
    } catch (const std::exception& e) {
        ErrorState::instance().set_error("Exception copying models in setModels: " + std::string(e.what()));
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown exception copying models in setModels.");
        return MARC_E_FAIL;
    }

    if (models.empty()) {
        ErrorState::instance().set_error("No models provided to setModels.");
        return MARC_E_FAIL;
    }

    for (const auto& model : models) 
    {
        if (model.path.empty()) {
            ErrorState::instance().set_error("An empty STL model file path was provided.");
            return MARC_E_FAIL;
        }
        try {
            if (!std::filesystem::exists(model.path)) {
                ErrorState::instance().set_error("STL model file does not exist: " + model.path);
                return MARC_E_FAIL;
            }
        } catch (const std::filesystem::filesystem_error& e) {
            ErrorState::instance().set_error("Filesystem error checking model path '" + model.path + "': " + e.what());
            return MARC_E_FAIL;
        } catch (...) {
            ErrorState::instance().set_error("Unknown error checking model path: " + model.path);
            return MARC_E_FAIL;
        }
        this->model_paths.push_back(model.path);
    }

    if (models[0].buildconfig.empty()) {
        ErrorState::instance().set_error("Build configuration JSON file path is empty.");
        return MARC_E_FAIL;
    }
    try {
        if (!std::filesystem::exists(models[0].buildconfig)) {
            ErrorState::instance().set_error("Build configuration JSON file does not exist: " + models[0].buildconfig);
            return MARC_E_FAIL;
        }
    } catch (const std::filesystem::filesystem_error& e) {
        ErrorState::instance().set_error("Filesystem error checking config path '" + models[0].buildconfig + "': " + e.what());
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown error checking config path: " + models[0].buildconfig);
        return MARC_E_FAIL;
    }

    this->configfile_json = models[0].buildconfig;
    std::cout << "ConfigFilesPath: " << this->configfile_json << std::endl;

    return MARC_S_OK;
}
MarcErrorCode MarcAPI::updateModel()
{
    //try {
        // Create a build plate with the models
        //auto build_plate_result = create_build_plate();
        //if (!build_plate_result) {
          //  std::cout << "Failed to create build plate." << std::endl;
          //  return MARC_E_FAIL;
       // }
       // this->buildPlate = std::move(*build_plate_result);
        //std::cout << "Successfully created build plate." << std::endl;

        // Continue with further model setup if required
      // return MARC_S_OK;

        // Defensive: check buildPlate pointers if needed (not shown in this snippet)

        // Optionally, continue with further model setup if required
        // (If not needed, remove the unreachable code below)

        // Example: If you want to keep the old logic, move it here after buildPlate creation
       // if (this->conFigure() != MARC_S_OK) {
          //  std::cerr << "Error: Failed to configure the configuration objects." << std::endl;
          //  return MARC_E_FAIL;
       // }

        if (!slm_model) {
            slm_model = std::make_unique<Slic3r::Model>();
        }
        if (this->m_models.empty()) {
            ErrorState::instance().set_error("Cannot update model: no input STL models have been configured.");
            return MARC_E_FAIL;
        }

        // Properly delete existing heap-allocated ModelObject* instances (prevents memory leak!)
        slm_model->clear_objects();
        Slic3r::ModelObject* modobj = slm_model->add_object();
        if (!modobj) {
            ErrorState::instance().set_error("Failed to allocate Slic3r::ModelObject.");
            return MARC_E_FAIL;
        }

        for (const auto& model : this->m_models) 
        {
            if (!std::filesystem::exists(model.path)) {
                ErrorState::instance().set_error("STL file not found during updateModel: " + model.path);
                return MARC_E_FAIL;
            }

            Slic3r::TriangleMesh mesh;
            std::filesystem::path file_path = model.path;
            std::string filename = file_path.filename().string();

            try {
                mesh.ReadSTLFile(file_path.string());
                if (mesh.facets_count() == 0) {
                    ErrorState::instance().set_error("STL mesh has 0 facets (empty or corrupt): " + file_path.string());
                    return MARC_E_FAIL;
                }
                Slic3r::ModelVolume* stlvolumeptr = modobj->add_volume(mesh);
                if (!stlvolumeptr) {
                    ErrorState::instance().set_error("Failed to add mesh volume for file: " + file_path.string());
                    return MARC_E_FAIL;
                }

                stlvolumeptr->name = filename;
                stlvolumeptr->modifier = false;
                stlvolumeptr->rotate(model.roll, Slic3r::Axis::X);
                stlvolumeptr->rotate(model.pitch, Slic3r::Axis::Y);
                stlvolumeptr->rotate(model.yaw, Slic3r::Axis::Z);
                stlvolumeptr->input_file = file_path.string();
                stlvolumeptr->input_file_obj_idx = 0; // Assuming single object per file
                stlvolumeptr->input_file_vol_idx = model.number; // Assuming single volume per object

            } catch (const std::exception& e) {
                ErrorState::instance().set_error("Error loading STL '" + file_path.string() + "': " + e.what());
                return MARC_E_FAIL;
            } catch (...) {
                ErrorState::instance().set_error("Unknown error loading STL: " + file_path.string());
                return MARC_E_FAIL;
            }
        }

        if (slm_model->objects.empty()) {
            ErrorState::instance().set_error("Updated model contains no objects.");
            return MARC_E_FAIL;
        }
        for (auto* obj : slm_model->objects) {
            if (!obj || obj->volumes.empty()) {
                ErrorState::instance().set_error("Model object contains no volumes.");
                return MARC_E_FAIL;
            }
        }

        slm_model->add_default_instances();

        BoundingBoxf bb(Pointf(0, 0), Pointf(100, 100));
        modobj->arrange_volumes(this->spacing, &bb);

        modobj->update_bounding_box();
        modobj->center_around_origin();

        slm_model->arrange_objects(this->spacing);
        slm_model->repair();

        if (this->slm_print) 
        {
            this->slm_print->set_model(*slm_model);
        }

        try {
            this->slm_print->readSlmConfig(this->configfile_json);
            this->slm_print->apply_all_configs();
        } catch (const std::exception& e) {
            ErrorState::instance().set_error("Failed to apply SLM configuration: " + std::string(e.what()));
            return MARC_E_FAIL;
        } catch (...) {
            ErrorState::instance().set_error("Unknown error applying SLM configuration.");
            return MARC_E_FAIL;
        }

        return MARC_S_OK;
    //} catch (const std::exception& e) {
        //std::cerr << "Exception in updateModel: " << e.what() << std::endl;
        //return MARC_E_FAIL;
    //} catch (...) {
      //  std::cerr << "Unknown exception in updateModel." << std::endl;
        //return MARC_E_FAIL;
    //}
}

MarcErrorCode MarcAPI::exportSlmFile() {
    // Step 1: Update the model
    if (this->updateModel() != MARC_S_OK) {
        return MARC_E_FAIL;
    }

    if (!this->slm_print) {
        ErrorState::instance().set_error("Internal error: SlmPrint instance is null.");
        return MARC_E_FAIL;
    }

    // Use the name of the FIRST model on the build plate for [model name]_Slice.marc
    // and [model name]_SvgLayers_Slm
    std::string modelName = "Model";
    if (!this->m_models.empty() && !this->m_models.front().path.empty()) {
        const std::string firstStem = std::filesystem::path(this->m_models.front().path).stem().string();
        if (!firstStem.empty()) {
            modelName = firstStem;
        }
    }
    this->slm_print->set_model_name(modelName);

    // Dynamically create the "OutPut" folder at the same level as the running .exe file (no hardcoded paths)
    std::error_code ec;
    std::filesystem::path exeDir = getExecutableDir();
    if (exeDir.empty()) {
        exeDir = std::filesystem::current_path(ec);
        ec.clear();
    }

    std::filesystem::path outDirPath = exeDir / "OutPut";
    std::filesystem::create_directories(outDirPath, ec);
    if (ec) {
        ErrorState::instance().set_error("Failed to create OutPut directory '" + outDirPath.string() + "': " + ec.message());
        return MARC_E_FAIL;
    }

    std::filesystem::path absOutDir = std::filesystem::weakly_canonical(outDirPath, ec);
    if (ec || absOutDir.empty()) {
        absOutDir = outDirPath;
    }
    const std::string outputDir = absOutDir.string();

    // Produce [model name]_Slice.marc in OutPut, then read it back to generate [model name]_SvgLayers_Slm SVGs
    try {
        this->slm_print->write_svg_layers(outputDir);
    } catch (const std::exception& e) {
        ErrorState::instance().set_error("Failed to slice or export SLM/SVG files: " + std::string(e.what()));
        return MARC_E_FAIL;
    } catch (...) {
        ErrorState::instance().set_error("Unknown error occurred while slicing or exporting SLM/SVG files.");
        return MARC_E_FAIL;
    }

    // Resolve the exact saved paths for Qt5-independent user notification
    std::string savedMarcFile = this->slm_print->last_marc_file_path();
    if (savedMarcFile.empty()) {
        savedMarcFile = (absOutDir / (modelName + "_Slice.marc")).string();
    }
    std::string savedSvgFolder = this->slm_print->last_svg_dir_path();
    if (savedSvgFolder.empty()) {
        savedSvgFolder = (absOutDir / (modelName + "_SvgLayers_Slm")).string();
    }
    const std::string savedSupportStl = this->slm_print->last_support_stl_path();
    const std::string savedPartStl    = this->slm_print->last_part_stl_path();
    const SlmConfig& activeCfg        = this->slm_print->slm_config();

    std::ostringstream summary;
    summary << "DMLS slicing and .marc-based SVG export completed successfully.\n\n"
            << "Output Directory:\n   " << absOutDir.string() << "\n\n"
            << "1. MARC Binary Slice File:\n   " << savedMarcFile << "\n\n"
            << "2. Layer Scan Vector SVGs (generated from .marc):\n   " << savedSvgFolder;

    if (!savedSupportStl.empty()) {
        summary << "\n\n3. 3D Support Structure Mesh (" << activeCfg.support_type
                << (activeCfg.support_export_low_res ? ", low-res STL" : ", full-res STL")
                << "):\n   " << savedSupportStl;
        if (!savedPartStl.empty()) {
            summary << "\n\n4. Elevated Part Visualization Mesh (.stl):\n   " << savedPartStl;
        }
    } else if (activeCfg.support_export_mesh) {
        if (!activeCfg.support_material || !activeCfg.support_3d_mesh_enabled) {
            summary << "\n\n3. 3D Support Structure Mesh (.stl):\n   Not exported (set both "
                       "\"support_material\": true and \"support_3d_mesh_enabled\": true in configuration JSON).";
        } else {
            summary << "\n\n3. 3D Support Structure Mesh (.stl):\n   No overhanging support geometry was needed.";
        }
    }

    DllNotifier::show_info("MARC Slicer - Export Complete", summary.str());

    return MARC_S_OK;
}
std::optional<std::pair<std::unique_ptr<Model>, std::map<int, ModelVolume*>>>
MarcAPI::create_build_plate()
{
    //using json = nlohmann::json;
    //std::cout << "Will create build plate." << std::endl;
    slm_model = std::make_unique<Model>();
    std::map<int, ModelVolume*> id_to_volume_map;

    // --- Create a single ModelObject ---
    ModelObject* obj = slm_model->add_object();
    if (!obj) {
        std::cerr << "Error: Failed to create ModelObject." << std::endl;
        return std::nullopt;
    }
    obj->name = "BuildPlate";  // Set a name for the object

    for (auto& m : this->m_models)
    {
        // --- Load main STL mesh ---
        TriangleMesh main_mesh;
        try {
            main_mesh.ReadSTLFile(m.path);
            if (main_mesh.facets_count() == 0) {
                std::cerr << "Error: Mesh is empty for file: " << m.path << std::endl;
                return std::nullopt;
            }
        } catch (const std::exception& e) {
            std::cerr << "Failed to read stl: " << m.path << " reason: " << e.what() << std::endl;
            return std::nullopt;
        }

        // --- Add mesh as a volume to the single ModelObject ---
        ModelVolume* vol = obj->add_volume(main_mesh);
        if (!vol) {
            std::cerr << "Error: Failed to add ModelVolume for file: " << m.path << std::endl;
            return std::nullopt;
        }
        vol->modifier = false;
        vol->name = m.path;  // Use the filename as the volume name
        vol->input_file = m.path; ///< Input file path
        vol->input_file_obj_idx=1; ///< Input file object index
        vol->input_file_vol_idx=m.number; ///< Input file volume index
        // --- Apply position & rotation ---
        // float roll, pitch;
        //std::cout << "Enter into the optimizer." << std::endl;


        //Optimizations are computationaly expensive, so do using gui manually.
        //vol->optimize_mesh_orientations(roll,pitch);
        
        //m.roll = roll;
        //m.pitch = pitch;
        // If you want to save more data, add fields to InternalModel and set them here

        vol->rotate(m.roll, Axis::X);  // this applies the rotations coming from gui....
        vol->rotate(m.pitch, Axis::Y);
        id_to_volume_map[m.number] = vol;  // Store the volume pointer in the map
        // --- Set translation based on model position ---
        // --- Store object pointer for reference ---
        //id_to_object_map[1] = obj;  // all point to the same object
         std::cout << "Models rotated at: " << vol->best_roll <<" and "<< vol->best_pitch << std::endl;
    }
//  Arrange  here 
  
        slm_model->add_default_instances();

        BoundingBoxf bb(Pointf(0, 0), Pointf(100, 100)); // Define a bounding box for buildplate arrangement
        // Arrange volumes within the bounding box
        // Note: This assumes all volumes are in the same object, which is true in this case
        if (obj->volumes.empty()) {
            std::cerr << "Error: No volumes in the object to arrange." << std::endl;
            return std::nullopt;
        }
        // Assuming all volumes are in the same object, we can arrange them
        // Note: This assumes all volumes are in the same object, which is true in this case
        // If you have multiple objects, you might need to loop through them
        obj->arrange_volumes(5.0, &bb);

        obj->update_bounding_box();
        obj->center_around_origin();

       
        // After arranging, we can return the model and the id-to-volume map
        // Example: Loop around id_to_volume_map
        for (auto& m : this->m_models) {
            //std::cout << "InternalModel: path=" << m.path << ", number=" << m.number << ", roll=" << m.roll << ", pitch=" << m.pitch << std::endl;
        
        
        for (const auto& [id, model_volume_ptr] : id_to_volume_map) 
        {
            // id is the key (int), volume_ptr is ModelVolume*
            if (model_volume_ptr) {

                if (id == m.number)
                {  // Pointf build_plate_position;
                    // This is the volume corresponding to the current InternalModel
                    // You can access its properties or perform operations here
                
                    m.xpos = model_volume_ptr->mesh.build_plate_position.x;
                    m.ypos = model_volume_ptr->mesh.build_plate_position.y;
                   //m.zpos =0;// model_volume_ptr->mesh.bounding_box().min.z;
                }
                
                 std::cout << "Models arranged at: " << m.xpos <<" and "<< m.ypos << std::endl;
                
            }
        }
    }
     //model->arrange_objects(5.0);
       // model->repair();
       //this->slm_print->apply_config(this->print_config);
       if (this->slm_print) {
            //this->slm_print->apply_config(this->print_config);
            this->slm_print->set_model(*slm_model);
        }
      // this->m_models is fully updated with positions and orientations
    // Return the model and the id-to-volume map
        return std::make_optional(std::make_pair(std::move(slm_model), id_to_volume_map));
}
std::vector<InternalModel> MarcAPI::get_internal_models() 
{
    return this->m_models; // Return the vector of InternalModel
}


MarcErrorCode MarcAPI::arrangeBuildPlate()
{
    // This method is not implemented yet, but we can provide a placeholder

    return MARC_S_OK;
}


//----rest of the methods are not active yet, but are kept for future use


MarcErrorCode MarcAPI::setActions(const StringList& actions){
    /*this->actions.clear();
    for (const auto& action : actions) {
        if (action == "duplicate") {
            this->actions.push_back("duplicate");
        } else if (action == "duplicate_grid") {
            this->actions.push_back("duplicate_grid");
        } else if (action == "cut") {
            this->actions.push_back("cut");
        } else if (action == "cut_x") {
            this->actions.push_back("cut_x");
        } else if (action == "cut_y") {
            this->actions.push_back("cut_y");
        } else if (action == "cut_grid") {
            this->actions.push_back("cut_grid");
        } else if (action == "split") {
            this->actions.push_back("split");
        } else if (action == "repair") {
            this->actions.push_back("repair");
        } else if (action == "info") {
            this->actions.push_back("info");
        } else if (action == "print") {
            this->actions.push_back("print");
        }
    }*/
    return MARC_S_OK;
}
MarcErrorCode MarcAPI::setTransforms(const StringList& transforms){
    this->actions.clear();
    for (const auto& transform : transforms) {
        if (transform == "duplicate") {
            this->actions.push_back("duplicate");
        } else if (transform == "duplicate_grid") {
            this->actions.push_back("duplicate_grid");
        } else if (transform == "cut") {
            this->actions.push_back("cut");
        } else if (transform == "cut_x") {
            this->actions.push_back("cut_x");
        } else if (transform == "cut_y") {
            this->actions.push_back("cut_y");
        } else if (transform == "cut_grid") {
            this->actions.push_back("cut_grid");
        } else if (transform == "split") {
            this->actions.push_back("split");
        } else if (transform == "repair") {
            this->actions.push_back("repair");
        } else if (transform == "info") {
            this->actions.push_back("info");
        } else if (transform == "print") {
            this->actions.push_back("print");
        }
    }
    return MARC_S_OK;
}


MarcErrorCode MarcAPI::conFigure()
{
   // this->config_def.merge(cli_actions_config_def);
   // this->config_def.merge(cli_transform_config_def);
   // this->config_def.merge(cli_misc_config_def);
   // this->config_def.merge(print_config_def);
    //this->config.def = &this->config_def;

   // std::cout << "Configurations Path size: " << this->configfiles_paths.size() << std::endl;
    //std::cout << "Models Path  size: " << this->model_paths.size() << std::endl;
    //for (const auto& file_path : this->configfiles_paths) 
    //{
        std::string filename = configfile_json.filename().string();
        std::string name = configfile_json.stem().string();

        //std::cout << "Trying to load config file: " << file_path.string() << std::endl;

        if (!std::filesystem::exists(configfile_json)) 
        {
            std::cout << "No such file: " << configfile_json << std::endl;
            return MARC_E_FAIL;
        }

        //DynamicPrintConfig c;
        //FullPrintConfig c;
        //--------------------------------------
    

//-----------------------------
          try {
   
             //full_print_config.load(configfile_path.string());

            //std::cout << "Config file loaded successfully: " << file_path.string() << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "Error while reading config file: " << e.what() << std::endl;
            return MARC_E_FAIL;
        } catch (...) {
            std::cerr << "Unknown error while reading config file." << std::endl;
            return MARC_E_FAIL;
        }


           
        
        try {
        //this->full_print_config.validate();
    } catch (std::exception &e) {
        //Slic3r::Log::error("CLI") << "Config validation error: "<< e.what() << std::endl;
        exit(EXIT_FAILURE);
    }

      

        //this->print_config.apply(full_print_config, true);
       // c.normalize();
        //this->print_config.apply(c);
    //}

    
    // apply command line options to a more specific DynamicPrintConfig which provides normalize()
    // (command line options override --load files)
    //this->print_config.apply(config, true);
    //this->print_config.normalize();
   // this->config.apply(this->print_config, true);
    //Slic3r::Log::debug("CLI") << "Print config normalized" << std::endl;
    // create a static (full) print config to be used in our logic
    //this->full_print_config.apply(this->print_config, true);
   // Slic3r::Log::debug("CLI") << "Full print config created" << std::endl;
    // validate config
  
    //Slic3r::Log::debug("CLI") << "Config validated" << std::endl;

    return MARC_S_OK;
}

MarcErrorCode MarcAPI::conFigure_old()
{
         /* Slic3r::ConfigDef config_def;
    Slic3r::DynamicConfig config;
    Slic3r::DynamicPrintConfig print_config;
    Slic3r::FullPrintConfig full_print_config;*/
    //std::cout << "In Configuration: "  << std::endl;
   
   /* this->config_def.merge(cli_actions_config_def);
    this->config_def.merge(cli_transform_config_def);
    this->config_def.merge(cli_misc_config_def);
    this->config_def.merge(print_config_def);
    this->config.def = &this->config_def;

    // load config files supplied via --load
    //std::cout << "Configurations size: " << this->configfiles_paths.size() << std::endl;
    for (const auto& file_path : this->configfiles_paths) 
    {
        std::string filename = file_path.filename().string();  // "my_file.txt"
        std::string name = file_path.stem().string();          // "my_file" (no extension)
        //std::string extension = filePath.extension().string();// ".txt"
		if (!std::filesystem::exists(file_path.string()))
         {
            //std::cout << "No such file: " << file_path << std::endl;
            return  MARC_E_FAIL;
         }
	
        DynamicPrintConfig c;
		//-here it reads the given .ini file and loads all the values..from file.
        try {
            c.load(file_path.string());  // -loads if *.ini file. note *.ini is value of --load command
            } catch (std::exception &e) 
            {
            //std::cerr << "Error while reading config file: " << e.what() << std::endl;
            return  MARC_E_FAIL;
            }
        c.normalize();
        this->print_config.apply(c);
    }*/
    return MARC_S_OK;
}
    




    


    //-Reading the model or models completes here....
    // loop through transform options

MarcErrorCode MarcAPI::duplicate_model_objects_within_bed( ) 

{   /*
    const Slic3r::BoundingBoxf bb{ this->full_print_config.bed_shape.values };
        //for (auto &model : this->slm_models) {
    const bool all_objects_have_instances = std::none_of(
    slm_model->objects.begin(), slm_model->objects.end(),
    [](Slic3r::ModelObject* o){ return o->instances.empty(); }
            );
    if (all_objects_have_instances) {
                // if all input objects have defined position(s) apply duplication to the whole model
        slm_model->duplicate(this->config.getInt("duplicate"), this->full_print_config.min_object_distance(), &bb);
        } else {
        slm_model->add_default_instances();
        slm_model->duplicate_objects(this->config.getInt("duplicate"), this->full_print_config.min_object_distance(), &bb);
        }
        */
    return MARC_E_NOTIMPL;
}



// Center all objects of the model around a point `P` (in XY)
MarcErrorCode MarcAPI::center_model_objects_around_point( const Slic3r::Pointf& P)
{

   // slm_model->add_default_instances();
        // this affects instances:
   // slm_model->center_instances_around_point(P);
        // this affects volumes:
   // slm_model->align_to_ground();
    return MARC_S_OK;
}


 
        //else if (opt_key == "duplicate") 
MarcErrorCode MarcAPI::duplicate()
{  /*
    const Slic3r::BoundingBoxf bb{ this->full_print_config.bed_shape.values };
           
        const bool all_objects_have_instances = std::none_of(
        slm_model->objects.begin(), slm_model->objects.end(),
        [](Slic3r::ModelObject* o){ return o->instances.empty(); }
        );
        if (all_objects_have_instances) {
                    // if all input objects have defined position(s) apply duplication to the whole model
            slm_model->duplicate(this->config.getInt("duplicate"), this->full_print_config.min_object_distance(), &bb);
            } else {
            slm_model->add_default_instances();
            slm_model->duplicate_objects(this->config.getInt("duplicate"), this->full_print_config.min_object_distance(), &bb);
            }*/
            return MARC_S_OK;
 } 
 //else if (opt_key == "duplicate_grid")
MarcErrorCode MarcAPI::duplicate_grid()       
{
    /*auto &ints = this->config.opt<Slic3r::ConfigOptionInts>("duplicate_grid")->values;
    const int x = ints.size() > 0 ? ints.at(0) : 1;
    const int y = ints.size() > 1 ? ints.at(1) : 1;
    const double distance = this->full_print_config.duplicate_distance.value;
            //for (auto &model : this->slm_models)
    slm_model->duplicate_objects_grid(x, y, (distance > 0) ? distance : 6);  // TODO: this is not the right place for setting a default
    */
    return MARC_S_OK;
} 
       // else if (opt_key == "center")
MarcErrorCode MarcAPI::around_center() 
{
    if (!this->slm_model) {
        ErrorState::instance().set_error("Cannot center model: model is not initialized.");
        return MARC_E_FAIL;
    }
    this->slm_model->add_default_instances();
    this->slm_model->center_instances_around_point(Slic3r::Pointf(0, 0));
    this->slm_model->align_to_ground();
    return MARC_S_OK;
}
MarcErrorCode MarcAPI::alignXY(const float& px,const float& py) 
{  
    if (!this->slm_model) {
        ErrorState::instance().set_error("Cannot align model: model is not initialized.");
        return MARC_E_FAIL;
    }
    Slic3r::BoundingBoxf3 bb{ slm_model->bounding_box() };
    for (auto* obj : slm_model->objects) {
        if (obj) {
            obj->translate(-(bb.min.x - px), -(bb.min.y - py), -bb.min.z);
        }
    }
    return MARC_S_OK;
} 
            
MarcErrorCode MarcAPI::rotateZ(const float& angle)
{
    if (!this->slm_model) {
        ErrorState::instance().set_error("Cannot rotate model: model is not initialized.");
        return MARC_E_FAIL;
    }
    for (auto* o : slm_model->objects) {
        if (o) o->rotate(Geometry::deg2rad(angle), Z);
    }
    return MARC_S_OK;
} 
MarcErrorCode MarcAPI::rotateX(const float& angle) 
{
    if (!this->slm_model) {
        ErrorState::instance().set_error("Cannot rotate model: model is not initialized.");
        return MARC_E_FAIL;
    }
    for (auto* o : slm_model->objects) {
        if (o) o->rotate(Geometry::deg2rad(angle), X);
    }
    return MARC_S_OK;
} 
MarcErrorCode MarcAPI::rotateY(const float& angle) 
{      
    if (!this->slm_model) {
        ErrorState::instance().set_error("Cannot rotate model: model is not initialized.");
        return MARC_E_FAIL;
    }
    for (auto* o : slm_model->objects) {
        if (o) o->rotate(Geometry::deg2rad(angle), Y);
    }
    return MARC_S_OK;
} 
MarcErrorCode MarcAPI::scale(const float& s) 
{
    if (!this->slm_model) {
        ErrorState::instance().set_error("Cannot scale model: model is not initialized.");
        return MARC_E_FAIL;
    }
    if (s <= 0.0f) {
        ErrorState::instance().set_error("Invalid scale factor (must be > 0).");
        return MARC_E_INVALID;
    }
    for (auto* o : slm_model->objects) {
        if (o) o->scale(s);
    }
    return MARC_S_OK;
} 
        
MarcErrorCode MarcAPI::scaleToFit() 
{
          /*  const auto opt = config.opt<ConfigOptionPoint3>(opt_key);
            if (!opt->is_positive_volume()) {
                Slic3r::Log::error("CLI") << "--scale-to-fit requires a positive volume" << std::endl;
                exit(EXIT_FAILURE);
            }
          
                for (auto &o : slm_model.objects)
                    // this affects volumes:
                    o->scale_to_fit(opt->value);*/
                    return MARC_E_NOTIMPL; 
} 
      
        //else if (opt_key == "cut" || opt_key == "cut_x" || opt_key == "cut_y")
MarcErrorCode MarcAPI::cut(std::string opt_key,float xx ,std::vector<Model>& new_models)  
{
            //std::vector<Model> new_models;
            
    slm_model->repair();
    slm_model->translate(0, 0, -slm_model->bounding_box().min.z);  // align to z = 0
    Slic3r::Model out;
        for (auto &o : slm_model->objects) {
            if (opt_key == "cut_x") {
                o->cut(X, xx, &out);
            } else if (opt_key == "cut_y") {
                o->cut(Y, xx, &out);
            } else if (opt_key == "cut") {
                o->cut(Z, xx, &out);
            }
                }
                
                // add each resulting object as a distinct model
    if (out.objects.size() >= 2) {
        Slic3r::Model upper, lower;
        auto upper_obj = upper.add_object(*out.objects[0]);
        auto lower_obj = lower.add_object(*out.objects[1]);
        if (upper_obj && upper_obj->facets_count() > 0) new_models.push_back(upper);
        if (lower_obj && lower_obj->facets_count() > 0) new_models.push_back(lower);
    } else {
        Slic3r::Log::error("CLI") << "Cut operation did not produce enough objects." << std::endl;
    }
            
            
            // TODO: copy less stuff around using pointers
            //this->models = new_models;
            
    //if (this->actions.empty())
        this->actions.push_back("export_stl");
        return MARC_S_OK;
} 
        
        
       // else if (opt_key == "cut_grid") 
MarcErrorCode MarcAPI::cut_grid(std::string opt_key,std::vector<Model>& new_models)      
{
            //std::vector<Model> new_models;
             
    Slic3r::TriangleMesh mesh = this->slm_model->mesh();
    mesh.repair();
            
    Slic3r::TriangleMeshPtrs meshes ;//= mesh.cut_by_grid(config.opt<Slic3r::ConfigOptionPoint>("cut_grid")->value);
    size_t i = 0;
    for (const auto& m : meshes) {
        Slic3r::Model out;
        auto o = out.add_object();
        o->add_volume(*m);
        o->input_file += "_" + std::to_string(i++);
    }
            
            
            // TODO: copy less stuff around using pointers
           // this->models = new_models;
            
    //if (this->actions.empty())
        this->actions.push_back("export_stl");
        return MARC_S_OK;
} 
        
       // else if (opt_key == "split") 
MarcErrorCode MarcAPI::split()  
{
         
    //this->slm_model->split();
    return MARC_S_OK;
} 
       // else if (opt_key == "repair") 
        
MarcErrorCode MarcAPI::repair()        
{
           
   // this->slm_model->repair();
    return MARC_S_OK;
}


    
    // loop through action options
   // for (auto const &opt_key : this->actions) 

    
    //else if (opt_key == "save") 
MarcErrorCode MarcAPI::save_conf()   
{
   // this->print_config.save(config.getString("save"));
    return MARC_S_OK;
} 
    
// else if (opt_key == "info")
MarcErrorCode MarcAPI::info() 
{
            // --info works on unrepaired model      
    //this->slm_model->add_default_instances();
    //this->slm_model->print_info();
    return MARC_S_OK;
            
} 


MarcErrorCode MarcAPI::exportslasvg()
         {     //this->updateModel();
            //for (const Model &model : this->models) {
                //Slic3r::SLAPrint print(slm_model.get()); // initialize print with model
                //print.config.apply(this->print_config, true); // apply configuration
               // print.slice(); // slice file
                //const std::string outfile = this->output_filepath(*(slm_model.get()), IO::SVG);
                //print.write_svg(outfile); // write SVG
                //std::cout << "SVG file exported to " << outfile << std::endl;
                return MARC_S_OK;
               /* std::unique_ptr<SLAPrint> print(new SLAPrint(&model));
                print->config.apply(this->print_config, true); // apply configuration
                print->slice(); // slice file
                const std::string outfile = this->output_filepath(model, IO::SVG);
                print->write_svg(outfile); // write SVG
                boost::nowide::cout << "SVG file exported to " << outfile << std::endl;*/
    //print->to_marc();  will port this method to marc...
                //Marc::ExportMarcSlice conversion(std::move(print));

           // }
        } 
        
        
        
        //else if (opt_key == "export_gcode") 


       // else if (opt_key == "print") 
MarcErrorCode MarcAPI::print()
{   return MARC_E_NOTIMPL; 
   
}
    
    
     
    


MarcErrorCode MarcAPI::print_help(bool include_print_options) 
{  /*
    std::cout
        << "Slic3r " << SLIC3R_VERSION << " (build commit: " << BUILD_COMMIT << ")" << std::endl
        << "https://slic3r.org/ - https://github.com/slic3r/Slic3r" << std::endl << std::endl
        << "Usage: slic3r [ ACTIONS ] [ TRANSFORM ] [ OPTIONS ] [ file.stl ... ]" << std::endl
        << std::endl
        << "Actions:" << std::endl;
   // cli_actions_config_def.print_cli_help(std::cout, false);
    
    std::cout
        << std::endl
        << "Transform options:" << std::endl;
        //cli_transform_config_def.print_cli_help(std::cout, false);
    
    std::cout
        << std::endl
        << "Other options:" << std::endl;
        //cli_misc_config_def.print_cli_help(std::cout, false);
    
    if (include_print_options) {
        std::cout << std::endl;
        //print_config_def.print_cli_help(std::cout, true);
    } else {
        std::cout
            << std::endl
            << "Run --help-options to see the full listing of print/G-code options." << std::endl;
    }*/
    return MARC_S_OK;
}

/// @brief 
/// @param format 
MarcErrorCode MarcAPI::export_model(IO::ExportFormat format) 
{
    
        //const std::string outfile = this->output_filepath(this->slm_model, format);
        
        //IO::write_model.at(format)(slm_model, outfile);
       // std::cout << "File exported to " << outfile << std::endl;
        return MARC_S_OK;
    
}

void Marc::MarcAPI::registerProgressCallback(ProgressCallback cb)
{
}

std::string
MarcAPI::output_filepath(const Model &model, IO::ExportFormat format) const 
{
    // get the --output-filename-format option
    std::string filename_format ;//= this->print_config.getString("output_filename_format", "[input_filename_base]");
    
    // strip the file extension and add the correct one
    filename_format = filename_format.substr(0, filename_format.find_last_of("."));
    filename_format += "." + IO::extensions.at(format);
    
    // this is the same logic used in Print::output_filepath()
    // TODO: factor it out to a single place?
    
    // find the first input_file of the model
    std::filesystem::path input_file;
    for (auto o : slm_model->objects) {
        if (!o->input_file.empty()) {
            input_file = o->input_file;
            break;
        }
    }
    
    // compute the automatic filename
    PlaceholderParser pp;
    pp.set("input_filename", input_file.filename().string());
    pp.set("input_filename_base", input_file.stem().string());
    //pp.apply_config(config);
    const std::string filename = pp.process(filename_format);
    
    // use --output when available
    std::string outfile;//{ config.getString("output", "") };
    if (!outfile.empty()) {
        // if we were supplied a directory, use it and append our automatically generated filename
        const std::filesystem::path out(outfile);
        if (std::filesystem::is_directory(out))
            outfile = (out / filename).string();
    } else {
        outfile = (input_file.parent_path() / filename).string();
    }
    
    return outfile;
}

/*Slic3r::DynamicPrintConfig  MarcAPI::volumeconfig(std::string file)
{    	
if (!std::filesystem::exists(file)) {
            std::cout << "No such file: " << file << std::endl;
            exit(1);
        }
	 DynamicPrintConfig c;
		// Here it reads the given .ini file and loads all the values..from file.
        try {
            c.load(file);  //  loads if *.ini file. note *.ini is value 0f --load command
        } catch (std::exception &e) {
            std::cout << "Error while reading config file: " << e.what() << std::endl;
            exit(1);
        }
        c.normalize();
        //print_config.apply(c);
    return c;

}
*/


MarcErrorCode MarcAPI::setConfigs(const PathList& _configfiles_paths) {
    // Check if any paths are empty or invalid before processing
    if (_configfiles_paths.empty()) {
        //std::cerr << "No config files provided." << std::endl;
        return MARC_E_FAIL;
    }

    // Loop through all paths and check if they exist
    for (const auto& path : _configfiles_paths) {
        // Validate path is not empty and exists
        if (path.empty()) {
            //std::cerr << "Empty path found in config list." << std::endl;
            return MARC_E_FAIL;
        }
        
        // Try to check if the file exists
        try {
            if (!std::filesystem::exists(path)) {
                //std::cerr << "Config file does not exist: " << path << std::endl;
                return MARC_E_FAIL;
            }
        } catch (const std::filesystem::filesystem_error& e) {
            // Catch any filesystem errors (e.g., malformed paths or permission issues)
            //std::cerr << "Filesystem error when checking path " << path << ": " << e.what() << std::endl;
            return MARC_E_FAIL;
        } catch (...) {
            //std::cerr << "Unknown error occurred while checking path: " << path << std::endl;
            return MARC_E_FAIL;
        }
    }

    // Move the config paths into the member variable
    //this->configfiles_json = std::move(_configfiles_paths);
    //std::cout << "Configurations Path size at setConfigs: " << this->configfiles_paths.size() << std::endl;
    // Log the size of the config files list
   // std::cout << "out Configpaths size: " << this->configfiles_paths.size() << std::endl;

    return MARC_S_OK;
}




/// @brief 
/// @param configfile_json 
/// @return 
MarcErrorCode MarcAPI::set_config_json( const std::filesystem::path filePath_)
{
    if (filePath_.empty()) {
        // std::cerr << "Empty model path provided." << std::endl;
         return MARC_E_FAIL;
     }
    
    
     try {
         if (!std::filesystem::exists(filePath_)) {
             //std::cerr << "Model file does not exist: " << path << std::endl;
             return MARC_E_FAIL;
         }
     } catch (const std::filesystem::filesystem_error& e) {
         //std::cerr << "Filesystem error checking path: " << path << "\n"
                   //<< "Error: " << e.what() << std::endl;
         return MARC_E_FAIL;
     } catch (...) {
        // std::cerr << "Unknown error checking path: " << path << std::endl;
         return MARC_E_FAIL;
     }


    //this->stylesfile_json=filePath_;
return MARC_S_OK;
}

inline std::filesystem::path MarcAPI::getExecutableDir() {
    std::filesystem::path exePath;

#if defined(_WIN32)
    wchar_t buffer[32768];
    DWORD len = ::GetModuleFileNameW(nullptr, buffer, 32768);
    if (len > 0 && len < 32768) {
        buffer[len] = L'\0';
        exePath = std::filesystem::path(buffer);
    }

#elif defined(__APPLE__)
    char buffer[PATH_MAX];
    uint32_t size = sizeof(buffer);
    if (_NSGetExecutablePath(buffer, &size) == 0) {
        exePath = std::filesystem::canonical(std::filesystem::path(buffer));
    }

#elif defined(__linux__)
    char buffer[PATH_MAX];
    ssize_t len = readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
    if (len != -1) {
        buffer[len] = '\0';
        exePath = std::filesystem::canonical(std::filesystem::path(buffer));
    }

#endif

    return exePath.parent_path();
}


// ...existing code...

//---
/*{
  "object_config": {
    "layer_height": 0.2,
    "infill_density": 20
  },
  "support_config": {
    "support_material": true,
    "support_z_distance": 0.2
  },
  "support_meshes": [
    "support1.stl",
    "support2.stl"
  ]
}*/
//--