//========================================================================
// raytrace_optix.cpp - OptiX 9.1 Hardware Ray Tracing for VRAD RTX
//========================================================================

#include "raytrace_optix.h"
#include "direct_lighting_gpu.h"
#include "raytrace.h"
#include "tier0/dbg.h"
#include "tier1/strtools.h"
#include "tier1/utlvector.h"
#include <mathlib/halton.h>

#include <cuda_runtime.h>
#include <optix.h>
#include <optix_function_table_definition.h>
#include <optix_stubs.h>

#include <fstream>
#include <vector>

//-----------------------------------------------------------------------------
// OptiX Error Handling
//-----------------------------------------------------------------------------
#define OPTIX_CHECK(call)                                                      \
  do {                                                                         \
    OptixResult res = call;                                                    \
    if (res != OPTIX_SUCCESS) {                                                \
      Warning("OptiX Error at %s:%d - %s\n", __FILE__, __LINE__,               \
              optixGetErrorName(res));                                         \
      return false;                                                            \
    }                                                                          \
  } while (0)

// For the steps that have no CPU fallback behind them: a failure stops the
// compile, because the callers would go on with light nobody computed (#203).
#define OPTIX_CHECK_VOID(call)                                                 \
  do {                                                                         \
    OptixResult res = call;                                                    \
    if (res != OPTIX_SUCCESS)                                                  \
      GPULightingFailed(#call, optixGetErrorName(res));                        \
  } while (0)

#define CUDA_CHECK(call)                                                       \
  do {                                                                         \
    cudaError_t err = call;                                                    \
    if (err != cudaSuccess) {                                                  \
      Warning("CUDA Error at %s:%d - %s\n", __FILE__, __LINE__,                \
              cudaGetErrorString(err));                                        \
      return false;                                                            \
    }                                                                          \
  } while (0)

#define CUDA_CHECK_VOID(call)                                                  \
  do {                                                                         \
    cudaError_t err = call;                                                    \
    if (err != cudaSuccess)                                                    \
      GPULightingFailed(#call, cudaGetErrorString(err));                       \
  } while (0)

//-----------------------------------------------------------------------------
// Static member definitions
//-----------------------------------------------------------------------------
bool RayTraceOptiX::s_bInitialized = false;
char RayTraceOptiX::s_szDeviceName[256] = {0};
int RayTraceOptiX::s_nDeviceMemoryMB = 0;

void *RayTraceOptiX::s_context = nullptr;
void *RayTraceOptiX::s_module = nullptr;
void *RayTraceOptiX::s_pipeline = nullptr;
void *RayTraceOptiX::s_raygenPG = nullptr;
void *RayTraceOptiX::s_missPG = nullptr;
void *RayTraceOptiX::s_hitgroupPG = nullptr;

void *RayTraceOptiX::s_d_gas_output_buffer = nullptr;
unsigned long long RayTraceOptiX::s_gas_handle = 0;

void *RayTraceOptiX::s_d_sbt_buffer = nullptr;

CUDATriangle *RayTraceOptiX::s_d_triangles = nullptr;
int RayTraceOptiX::s_triangleCount = 0;

RayBatch *RayTraceOptiX::s_d_rays[RayTraceOptiX::NUM_BUFFERS] = {nullptr,
                                                                 nullptr};
RayResult *RayTraceOptiX::s_d_results[RayTraceOptiX::NUM_BUFFERS] = {nullptr,
                                                                     nullptr};
int RayTraceOptiX::s_maxBatchSize = 0;

void *RayTraceOptiX::s_d_launchParams[RayTraceOptiX::NUM_BUFFERS] = {nullptr,
                                                                     nullptr};

void *RayTraceOptiX::s_streams[RayTraceOptiX::NUM_BUFFERS] = {nullptr, nullptr};
RayBatch *RayTraceOptiX::s_h_rays_pinned[RayTraceOptiX::NUM_BUFFERS] = {
    nullptr, nullptr};
RayResult *RayTraceOptiX::s_h_results_pinned[RayTraceOptiX::NUM_BUFFERS] = {
    nullptr, nullptr};

void *RayTraceOptiX::s_visRaygenPG = nullptr;
void *RayTraceOptiX::s_directLightingRaygenPG = nullptr;

CThreadMutex RayTraceOptiX::s_Mutex;

// Bounce GPU buffers
long long *RayTraceOptiX::s_d_csrOffsets = nullptr;
int *RayTraceOptiX::s_d_csrPatch = nullptr;
float *RayTraceOptiX::s_d_csrWeight = nullptr;
float3_t *RayTraceOptiX::s_d_reflectivity = nullptr;
float3_t *RayTraceOptiX::s_d_patchOrigin = nullptr;
float3_t *RayTraceOptiX::s_d_patchNormal = nullptr;
int *RayTraceOptiX::s_d_needsBumpmap = nullptr;
int *RayTraceOptiX::s_d_faceNumber = nullptr;
float3_t *RayTraceOptiX::s_d_emitlight = nullptr;
float3_t *RayTraceOptiX::s_d_addlight = nullptr;
float3_t *RayTraceOptiX::s_d_addlightBump = nullptr;
float3_t *RayTraceOptiX::s_d_bumpNormals = nullptr;
int RayTraceOptiX::s_bounceNumPatches = 0;
long long RayTraceOptiX::s_bounceTotalTransfers = 0;
long long RayTraceOptiX::s_bounceTransfersUploaded = 0;
bool RayTraceOptiX::s_bounceInitialized = false;

// Sky direction sample buffer (device)
float3_t *RayTraceOptiX::s_d_skyDirs = nullptr;
int RayTraceOptiX::s_numSkyDirs = 0;
float RayTraceOptiX::s_sunAngularExtent = 0.0f;

// Sky camera buffer (device)
GPUSkyCamera *RayTraceOptiX::s_d_skyCameras = nullptr;
int RayTraceOptiX::s_numSkyCameras = 0;

// Rays per sample for an area sun (-softsun), the first unjittered:
// GatherSampleSkyLightSSE's NSAMPLES_SUN_AREA_LIGHT.
static const int GPU_SUN_AREA_SAMPLES = 30;

// Texture Shadow Buffers
int *RayTraceOptiX::s_d_triMaterials = nullptr;
GPUTextureShadowTri *RayTraceOptiX::s_d_texShadowTris = nullptr;
unsigned char *RayTraceOptiX::s_d_alphaAtlas = nullptr;
bool RayTraceOptiX::s_textureShadowsEnabled = false;
bool RayTraceOptiX::s_backfaceWTShadowCull = false;
bool RayTraceOptiX::s_frontfaceWTShadowCull = false;

// Bounce GPU profiling accumulators (milliseconds from CUDA events)
static float s_bounceUploadMs = 0.0f;
static float s_bounceKernelMs = 0.0f;
static float s_bounceDownloadMs = 0.0f;
static int s_bounceProfileCount = 0;

//-----------------------------------------------------------------------------
// OptiX Launch Parameters - passed to GPU kernels (must match optix_kernels.cu)
//-----------------------------------------------------------------------------
struct OptixLaunchParams {
  const RayBatch *rays;
  RayResult *results;
  int num_rays;
  OptixTraversableHandle traversable;
  const CUDATriangle *triangles;

  // Visibility matrix (__raygen__patch_visibility)
  const GPUVisPatch *vis_patches;
  const GPUPatchPair *vis_pairs;
  unsigned char *vis_visible; // 1 = the pair sees each other

  // Direct Lighting Extension (Phase 2) — must match optix_kernels.cu
  const GPUSampleData *d_samples;
  const GPULight *d_lights;
  const GPUClusterLightList *d_clusterLists;
  const int *d_clusterLightIndices;
  const GPUFaceInfo *d_faceInfos;
  GPULightOutput *d_lightOutput;
  int num_samples;
  int num_lights;
  int num_clusters;

  // Sky Light Extension (Phase 2b) — must match optix_kernels.cu
  const float3_t *d_skyDirs; // Precomputed hemisphere sample directions
  int numSkyDirs;            // Number of sky sample directions (the CPU's count: 162 times its scale; 0 = none)
  float sunAngularExtent;    // Area sun jitter (0 = point sun)
  int numSunSamples;         // Samples for area sun (30 default, 0 = point sun)
  const GPUSkyCamera *d_skyCameras; // 3D skybox cameras (null = no recursion)
  int numSkyCameras;                // Number of sky cameras (0 = none)

  // Sun Shadow Anti-aliasing
  int sunShadowSamples;  // Sub-luxel position samples (default 16)
  float sunShadowRadius; // World-space jitter radius in units (default 4.0)

  // Texture Shadow Support
  const int *d_triMaterials; // Per-triangle material index (-1 = opaque)
  const GPUTextureShadowTri
      *d_texShadowTris;              // Per-material-entry UV + atlas info
  const unsigned char *d_alphaAtlas; // Flattened alpha texture data
  int textureShadowsEnabled;         // 1 if texture shadows active, 0 otherwise
  int backfaceWTShadowCull;  // 1 if backface culling for texture shadows
  int frontfaceWTShadowCull; // 1 if frontface culling for texture shadows
};

// Embedded PTX (will be set during build or loaded from file)
static std::vector<char> s_ptxCode;

//-----------------------------------------------------------------------------
// OptiX logging callback
//-----------------------------------------------------------------------------
static void optixLogCallback(unsigned int level, const char *tag,
                             const char *message, void *cbdata) {
  if (level <= 2) {
    Warning("[OptiX %s] %s\n", tag, message);
  }
}

//-----------------------------------------------------------------------------
// Load PTX from file
//-----------------------------------------------------------------------------
static bool LoadPTX(const char *filename) {
  // Try loading from same directory as executable
  char fullPath[MAX_PATH];

  // First try current directory
  V_snprintf(fullPath, sizeof(fullPath), "%s", filename);

  std::ifstream file(fullPath, std::ios::binary | std::ios::ate);
  if (!file.is_open()) {
    // Try bin directory
    V_snprintf(fullPath, sizeof(fullPath), "bin\\x64\\%s", filename);
    file.open(fullPath, std::ios::binary | std::ios::ate);
  }

  if (!file.is_open()) {
    Warning("Failed to open PTX file: %s\n", filename);
    return false;
  }

  size_t size = file.tellg();
  file.seekg(0, std::ios::beg);

  s_ptxCode.resize(size + 1);
  if (!file.read(s_ptxCode.data(), size)) {
    Warning("Failed to read PTX file: %s\n", filename);
    return false;
  }
  s_ptxCode[size] = '\0';

  Msg("Loaded PTX: %s (%zu bytes)\n", filename, size);
  return true;
}

// The module and every pipeline linked from it must be given the same options.
static OptixPipelineCompileOptions GetPipelineOptions() {
  OptixPipelineCompileOptions pipelineOptions = {};
  pipelineOptions.usesMotionBlur = false;
  pipelineOptions.traversableGraphFlags =
      OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_SINGLE_GAS;
  pipelineOptions.numPayloadValues =
      7; // hit_t, hit_id, normal.xyz, skip_id, transparency
  pipelineOptions.numAttributeValues = 2;
  pipelineOptions.exceptionFlags = OPTIX_EXCEPTION_FLAG_NONE;
  pipelineOptions.pipelineLaunchParamsVariableName = "params";
  return pipelineOptions;
}

//-----------------------------------------------------------------------------
// Initialize OptiX
//-----------------------------------------------------------------------------
bool RayTraceOptiX::Initialize() {
  if (s_bInitialized)
    return true;

  Msg("Initializing OptiX 9.1 Hardware Ray Tracing...\n");

  // Initialize CUDA
  CUDA_CHECK(cudaFree(0)); // Initialize CUDA context

  int deviceCount = 0;
  CUDA_CHECK(cudaGetDeviceCount(&deviceCount));
  if (deviceCount == 0) {
    Warning("No CUDA-capable GPU found!\n");
    return false;
  }

  // Get device properties
  cudaDeviceProp prop;
  CUDA_CHECK(cudaGetDeviceProperties(&prop, 0));

  // Check for RTX capability (compute capability >= 7.5 for Turing)
  if (prop.major < 7 || (prop.major == 7 && prop.minor < 5)) {
    Warning(
        "GPU does not support RTX ray tracing (requires Turing or newer)\n");
    return false;
  }

  V_strncpy(s_szDeviceName, prop.name, sizeof(s_szDeviceName));
  s_nDeviceMemoryMB = (int)(prop.totalGlobalMem / (1024 * 1024));

  Msg("  Device: %s (RTX Capable)\n", s_szDeviceName);
  Msg("  Memory: %d MB\n", s_nDeviceMemoryMB);

  // Initialize OptiX
  OPTIX_CHECK(optixInit());

  // Create OptiX device context
  OptixDeviceContextOptions options = {};
  options.logCallbackFunction = optixLogCallback;
  options.logCallbackLevel = 3;

  CUcontext cuCtx = 0; // Use current CUDA context
  OPTIX_CHECK(optixDeviceContextCreate(cuCtx, &options,
                                       (OptixDeviceContext *)&s_context));

  // Load PTX
  if (!LoadPTX("optix_kernels.ptx")) {
    Warning("Failed to load OptiX PTX module\n");
    return false;
  }

  // Create module from PTX
  OptixModuleCompileOptions moduleOptions = {};
  moduleOptions.maxRegisterCount = OPTIX_COMPILE_DEFAULT_MAX_REGISTER_COUNT;
  moduleOptions.optLevel = OPTIX_COMPILE_OPTIMIZATION_DEFAULT;
  moduleOptions.debugLevel = OPTIX_COMPILE_DEBUG_LEVEL_NONE;

  OptixPipelineCompileOptions pipelineOptions = GetPipelineOptions();

  char log[2048];
  size_t logSize = sizeof(log);

  OPTIX_CHECK(optixModuleCreate((OptixDeviceContext)s_context, &moduleOptions,
                                &pipelineOptions, s_ptxCode.data(),
                                s_ptxCode.size(), log, &logSize,
                                (OptixModule *)&s_module));

  if (logSize > 1)
    Msg("OptiX Module Log: %s\n", log);

  // Create program groups
  OptixProgramGroupOptions pgOptions = {};

  // Ray generation
  OptixProgramGroupDesc raygenDesc = {};
  raygenDesc.kind = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
  raygenDesc.raygen.module = (OptixModule)s_module;
  raygenDesc.raygen.entryFunctionName = "__raygen__visibility";

  logSize = sizeof(log);
  OPTIX_CHECK(optixProgramGroupCreate((OptixDeviceContext)s_context,
                                      &raygenDesc, 1, &pgOptions, log, &logSize,
                                      (OptixProgramGroup *)&s_raygenPG));

  // Visibility Ray Generation
  OptixProgramGroupDesc visRaygenDesc = {};
  visRaygenDesc.kind = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
  visRaygenDesc.raygen.module = (OptixModule)s_module;
  visRaygenDesc.raygen.entryFunctionName = "__raygen__patch_visibility";

  logSize = sizeof(log);
  OPTIX_CHECK(optixProgramGroupCreate(
      (OptixDeviceContext)s_context, &visRaygenDesc, 1, &pgOptions, log,
      &logSize, (OptixProgramGroup *)&s_visRaygenPG));

  // Direct Lighting Ray Generation (Phase 2)
  OptixProgramGroupDesc dlRaygenDesc = {};
  dlRaygenDesc.kind = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
  dlRaygenDesc.raygen.module = (OptixModule)s_module;
  dlRaygenDesc.raygen.entryFunctionName = "__raygen__direct_lighting";

  logSize = sizeof(log);
  OPTIX_CHECK(optixProgramGroupCreate(
      (OptixDeviceContext)s_context, &dlRaygenDesc, 1, &pgOptions, log,
      &logSize, (OptixProgramGroup *)&s_directLightingRaygenPG));

  // Miss program
  OptixProgramGroupDesc missDesc = {};
  missDesc.kind = OPTIX_PROGRAM_GROUP_KIND_MISS;
  missDesc.miss.module = (OptixModule)s_module;
  missDesc.miss.entryFunctionName = "__miss__visibility";

  logSize = sizeof(log);
  OPTIX_CHECK(optixProgramGroupCreate((OptixDeviceContext)s_context, &missDesc,
                                      1, &pgOptions, log, &logSize,
                                      (OptixProgramGroup *)&s_missPG));

  // Hit group
  OptixProgramGroupDesc hitgroupDesc = {};
  hitgroupDesc.kind = OPTIX_PROGRAM_GROUP_KIND_HITGROUP;
  hitgroupDesc.hitgroup.moduleCH = (OptixModule)s_module;
  hitgroupDesc.hitgroup.entryFunctionNameCH = "__closesthit__visibility";
  hitgroupDesc.hitgroup.moduleAH = (OptixModule)s_module;
  hitgroupDesc.hitgroup.entryFunctionNameAH = "__anyhit__visibility";

  logSize = sizeof(log);
  OPTIX_CHECK(optixProgramGroupCreate(
      (OptixDeviceContext)s_context, &hitgroupDesc, 1, &pgOptions, log,
      &logSize, (OptixProgramGroup *)&s_hitgroupPG));

  // Create pipeline. The visibility matrix's raygen is not in it: each of its
  // slots links a pipeline of its own (CreateVisSlots).
  OptixProgramGroup programGroups[] = {
      (OptixProgramGroup)s_raygenPG, (OptixProgramGroup)s_missPG,
      (OptixProgramGroup)s_hitgroupPG,
      (OptixProgramGroup)s_directLightingRaygenPG};

  OptixPipelineLinkOptions linkOptions = {};
  linkOptions.maxTraceDepth = 1;

  logSize = sizeof(log);
  OPTIX_CHECK(optixPipelineCreate(
      (OptixDeviceContext)s_context, &pipelineOptions, &linkOptions,
      programGroups, 4, log, &logSize, (OptixPipeline *)&s_pipeline));

  if (logSize > 1)
    Msg("OptiX Pipeline Log: %s\n", log);

  // Allocate double-buffered ray/result/param buffers for ping-pong pipelining
  s_maxBatchSize = 1000000; // 1M rays per batch
  for (int i = 0; i < NUM_BUFFERS; i++) {
    CUDA_CHECK(cudaMalloc(&s_d_rays[i], s_maxBatchSize * sizeof(RayBatch)));
    CUDA_CHECK(cudaMalloc(&s_d_results[i], s_maxBatchSize * sizeof(RayResult)));
    CUDA_CHECK(cudaMalloc(&s_d_launchParams[i], sizeof(OptixLaunchParams)));

    // Create CUDA stream for async operations
    CUDA_CHECK(cudaStreamCreate((cudaStream_t *)&s_streams[i]));

    // Allocate pinned (page-locked) host memory for async transfers
    CUDA_CHECK(cudaHostAlloc(&s_h_rays_pinned[i],
                             s_maxBatchSize * sizeof(RayBatch),
                             cudaHostAllocDefault));
    CUDA_CHECK(cudaHostAlloc(&s_h_results_pinned[i],
                             s_maxBatchSize * sizeof(RayResult),
                             cudaHostAllocDefault));
  }

  s_bInitialized = true;
  Msg("OptiX initialization complete.\n");
  return true;
}

//-----------------------------------------------------------------------------
// Query VRAM usage via cudaMemGetInfo
//-----------------------------------------------------------------------------
bool RayTraceOptiX::GetVRAMUsage(size_t &freeMB, size_t &totalMB) {
  if (!s_bInitialized) {
    freeMB = totalMB = 0;
    return false;
  }

  size_t freeBytes = 0, totalBytes = 0;
  cudaError_t err = cudaMemGetInfo(&freeBytes, &totalBytes);
  if (err != cudaSuccess) {
    freeMB = totalMB = 0;
    return false;
  }

  freeMB = freeBytes / (1024 * 1024);
  totalMB = totalBytes / (1024 * 1024);
  return true;
}

//-----------------------------------------------------------------------------
// Shutdown OptiX
//-----------------------------------------------------------------------------
void RayTraceOptiX::Shutdown() {
  if (!s_bInitialized)
    return;

  Msg("OptiX shutdown...\n");

  // Free double-buffered async streaming resources
  for (int i = 0; i < NUM_BUFFERS; i++) {
    if (s_streams[i]) {
      cudaStreamDestroy((cudaStream_t)s_streams[i]);
      s_streams[i] = nullptr;
    }
    if (s_h_rays_pinned[i]) {
      cudaFreeHost(s_h_rays_pinned[i]);
      s_h_rays_pinned[i] = nullptr;
    }
    if (s_h_results_pinned[i]) {
      cudaFreeHost(s_h_results_pinned[i]);
      s_h_results_pinned[i] = nullptr;
    }
    if (s_d_rays[i])
      cudaFree(s_d_rays[i]);
    if (s_d_results[i])
      cudaFree(s_d_results[i]);
    if (s_d_launchParams[i])
      cudaFree(s_d_launchParams[i]);
  }
  if (s_d_triangles)
    cudaFree(s_d_triangles);
  if (s_d_gas_output_buffer)
    cudaFree(s_d_gas_output_buffer);
  if (s_d_sbt_buffer)
    cudaFree(s_d_sbt_buffer);
  s_d_sbt_buffer = nullptr;

  FreeVisSlots();

  // Free sky direction buffer
  FreeSkyDirections();

  // Free sky camera buffer
  FreeSkyCameras();

  // Free texture shadow buffers
  FreeTextureShadowData();

  if (s_pipeline)
    optixPipelineDestroy((OptixPipeline)s_pipeline);
  if (s_raygenPG)
    optixProgramGroupDestroy((OptixProgramGroup)s_raygenPG);
  if (s_visRaygenPG)
    optixProgramGroupDestroy((OptixProgramGroup)s_visRaygenPG);
  if (s_directLightingRaygenPG)
    optixProgramGroupDestroy((OptixProgramGroup)s_directLightingRaygenPG);
  if (s_missPG)
    optixProgramGroupDestroy((OptixProgramGroup)s_missPG);
  if (s_hitgroupPG)
    optixProgramGroupDestroy((OptixProgramGroup)s_hitgroupPG);
  if (s_module)
    optixModuleDestroy((OptixModule)s_module);
  if (s_context)
    optixDeviceContextDestroy((OptixDeviceContext)s_context);

  s_bInitialized = false;
  Msg("OptiX shutdown complete.\n");
}

//-----------------------------------------------------------------------------
// Build scene (acceleration structure) from triangles
//-----------------------------------------------------------------------------
void RayTraceOptiX::BuildScene(
    const CUtlBlockVector<CacheOptimizedTriangle> &triangles,
    const CUtlVector<CacheOptimizedKDNode> &nodes,
    const CUtlVector<int> &triangle_indices, const CUtlVector<Vector> &vertices,
    const Vector &scene_min, const Vector &scene_max, bool bSingleAnyHit) {

  if (!s_bInitialized)
    GPULightingFailed("BuildScene", "called before Initialize");

  Msg("Building OptiX acceleration structure...\n");

  // Validate vertex data
  int numTriangles = triangles.Count();
  s_triangleCount = numTriangles;

  if (vertices.Count() != numTriangles * 3) {
    Error("RayTraceOptiX::BuildScene: vertex count mismatch! Expected %d, "
          "got %d\n",
          numTriangles * 3, vertices.Count());
  }

  // Convert vertices to float3 for OptiX
  std::vector<float3> optixVertices(numTriangles * 3);
  for (int i = 0; i < numTriangles * 3; i++) {
    const Vector &v = vertices[i];
    optixVertices[i] = make_float3(v.x, v.y, v.z);
  }

  // Upload vertices to GPU
  CUdeviceptr d_vertices;
  CUDA_CHECK_VOID(
      cudaMalloc((void **)&d_vertices, optixVertices.size() * sizeof(float3)));
  CUDA_CHECK_VOID(cudaMemcpy((void *)d_vertices, optixVertices.data(),
                             optixVertices.size() * sizeof(float3),
                             cudaMemcpyHostToDevice));

  // Build triangle indices (0, 1, 2, 3, 4, 5, ...)
  std::vector<uint32_t> indices(numTriangles * 3);
  for (int i = 0; i < numTriangles * 3; i++) {
    indices[i] = i;
  }

  CUdeviceptr d_indices;
  CUDA_CHECK_VOID(
      cudaMalloc((void **)&d_indices, indices.size() * sizeof(uint32_t)));
  CUDA_CHECK_VOID(cudaMemcpy((void *)d_indices, indices.data(),
                             indices.size() * sizeof(uint32_t),
                             cudaMemcpyHostToDevice));

  // Create build input
  OptixBuildInput buildInput = {};
  buildInput.type = OPTIX_BUILD_INPUT_TYPE_TRIANGLES;

  buildInput.triangleArray.vertexFormat = OPTIX_VERTEX_FORMAT_FLOAT3;
  buildInput.triangleArray.vertexStrideInBytes = sizeof(float3);
  buildInput.triangleArray.numVertices = (uint32_t)optixVertices.size();
  buildInput.triangleArray.vertexBuffers = &d_vertices;

  buildInput.triangleArray.indexFormat = OPTIX_INDICES_FORMAT_UNSIGNED_INT3;
  buildInput.triangleArray.indexStrideInBytes = sizeof(uint32_t) * 3;
  buildInput.triangleArray.numIndexTriplets = numTriangles;
  buildInput.triangleArray.indexBuffer = d_indices;

  // Disable face culling to match CUDA's double-sided plane-equation
  // intersection
  // The any-hit program adds a transparent triangle's alpha to the ray's
  // coverage, so it must see each triangle once: without the flag OptiX may
  // call it more than once for the same triangle (#190). Without texture
  // shadows a repeated call only re-runs the skip test, so the flag is left off.
  uint32_t inputFlags[] = {
      OPTIX_GEOMETRY_FLAG_DISABLE_TRIANGLE_FACE_CULLING |
      (bSingleAnyHit ? OPTIX_GEOMETRY_FLAG_REQUIRE_SINGLE_ANYHIT_CALL : 0u)};
  buildInput.triangleArray.flags = inputFlags;
  buildInput.triangleArray.numSbtRecords = 1;

  // Get memory requirements
  OptixAccelBuildOptions accelOptions = {};
  accelOptions.buildFlags =
      OPTIX_BUILD_FLAG_ALLOW_COMPACTION | OPTIX_BUILD_FLAG_PREFER_FAST_TRACE;
  accelOptions.operation = OPTIX_BUILD_OPERATION_BUILD;

  OptixAccelBufferSizes bufferSizes;
  OPTIX_CHECK_VOID(optixAccelComputeMemoryUsage((OptixDeviceContext)s_context,
                                                &accelOptions, &buildInput, 1,
                                                &bufferSizes));

  // Allocate temp and output buffers
  CUdeviceptr d_temp;
  CUDA_CHECK_VOID(cudaMalloc((void **)&d_temp, bufferSizes.tempSizeInBytes));
  CUDA_CHECK_VOID(
      cudaMalloc(&s_d_gas_output_buffer, bufferSizes.outputSizeInBytes));

  // Build acceleration structure
  OPTIX_CHECK_VOID(optixAccelBuild(
      (OptixDeviceContext)s_context, 0, &accelOptions, &buildInput, 1, d_temp,
      bufferSizes.tempSizeInBytes, (CUdeviceptr)s_d_gas_output_buffer,
      bufferSizes.outputSizeInBytes, (OptixTraversableHandle *)&s_gas_handle,
      nullptr, 0));

  CUDA_CHECK_VOID(cudaDeviceSynchronize());

  // Free temp buffers
  cudaFree((void *)d_temp);
  cudaFree((void *)d_vertices);
  cudaFree((void *)d_indices);

  // Upload triangle data for hit shader
  CUDA_CHECK_VOID(
      cudaMalloc(&s_d_triangles, numTriangles * sizeof(CUDATriangle)));

  std::vector<CUDATriangle> cudaTriangles(numTriangles);
  for (int i = 0; i < numTriangles; i++) {
    const TriIntersectData_t &tri = triangles[i].m_Data.m_IntersectData;
    cudaTriangles[i].nx = tri.m_flNx;
    cudaTriangles[i].ny = tri.m_flNy;
    cudaTriangles[i].nz = tri.m_flNz;
    cudaTriangles[i].d = tri.m_flD;
    cudaTriangles[i].triangle_id = tri.m_nTriangleID;
    for (int j = 0; j < 6; j++) {
      cudaTriangles[i].edge_eqs[j] = tri.m_ProjectedEdgeEquations[j];
    }
    cudaTriangles[i].coord_select0 = tri.m_nCoordSelect0;
    cudaTriangles[i].coord_select1 = tri.m_nCoordSelect1;
    cudaTriangles[i].flags = tri.m_nFlags;
    cudaTriangles[i].unused = 0;
  }

  CUDA_CHECK_VOID(cudaMemcpy(s_d_triangles, cudaTriangles.data(),
                             numTriangles * sizeof(CUDATriangle),
                             cudaMemcpyHostToDevice));

  // Build Shader Binding Table
  struct SbtRecord {
    char header[OPTIX_SBT_RECORD_HEADER_SIZE];
  };

  SbtRecord raygenRecord, missRecord, hitgroupRecord;

  OPTIX_CHECK_VOID(
      optixSbtRecordPackHeader((OptixProgramGroup)s_raygenPG, &raygenRecord));
  OPTIX_CHECK_VOID(
      optixSbtRecordPackHeader((OptixProgramGroup)s_missPG, &missRecord));
  OPTIX_CHECK_VOID(optixSbtRecordPackHeader((OptixProgramGroup)s_hitgroupPG,
                                            &hitgroupRecord));

  // Allocate SBT on device
  size_t sbtSize =
      sizeof(SbtRecord) * 5; // raygen, miss, hitgroup, visRaygen, dlRaygen
  void *d_sbt = nullptr; // s_d_sbt_buffer once it is filled: the scene is built
  CUDA_CHECK_VOID(cudaMalloc(&d_sbt, sbtSize));

  SbtRecord *h_sbt = new SbtRecord[5];
  h_sbt[0] = raygenRecord;
  h_sbt[1] = missRecord;
  h_sbt[2] = hitgroupRecord;

  // Pack visibility raygen header
  SbtRecord visRaygenRecord;
  OPTIX_CHECK_VOID(optixSbtRecordPackHeader((OptixProgramGroup)s_visRaygenPG,
                                            &visRaygenRecord));
  h_sbt[3] = visRaygenRecord;

  // Pack direct lighting raygen header (Phase 2)
  SbtRecord dlRaygenRecord;
  OPTIX_CHECK_VOID(optixSbtRecordPackHeader(
      (OptixProgramGroup)s_directLightingRaygenPG, &dlRaygenRecord));
  h_sbt[4] = dlRaygenRecord;

  CUDA_CHECK_VOID(
      cudaMemcpy(d_sbt, h_sbt, sbtSize, cudaMemcpyHostToDevice));
  delete[] h_sbt;
  s_d_sbt_buffer = d_sbt;

  Msg("  Triangles: %d\n", numTriangles);
  Msg("  GAS Size: %.2f MB\n",
      bufferSizes.outputSizeInBytes / (1024.0f * 1024.0f));
  Msg("OptiX acceleration structure built.\n");
}

//-----------------------------------------------------------------------------
// Trace a batch of rays (double-buffered ping-pong via 2 CUDA streams)
//
// Overlaps PCIe transfers with GPU compute by alternating between two
// independent buffer sets.  While stream A traces batch N, stream B can
// upload batch N+1 and the CPU can copy out batch N-1's results.
//-----------------------------------------------------------------------------
bool RayTraceOptiX::TraceBatch(const RayBatch *rays, RayResult *results,
                               int num_rays) {
  if (num_rays <= 0)
    return true;
  if (!s_bInitialized || !s_d_sbt_buffer)
    return false;

  AUTO_LOCK(s_Mutex);

  // SBT is invariant across batches — build once
  OptixShaderBindingTable sbt = {};
  sbt.raygenRecord = (CUdeviceptr)s_d_sbt_buffer;
  sbt.missRecordBase =
      (CUdeviceptr)s_d_sbt_buffer + OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordStrideInBytes = OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordCount = 1;
  sbt.hitgroupRecordBase =
      (CUdeviceptr)s_d_sbt_buffer + 2 * OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.hitgroupRecordStrideInBytes = OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.hitgroupRecordCount = 1;

  int raysProcessed = 0;
  int prevBufIdx = -1;       // Which buffer slot has in-flight GPU work
  int prevBatchSize = 0;     // Size of the previous in-flight batch
  int prevRaysProcessed = 0; // Output offset for the previous batch

  while (raysProcessed < num_rays) {
    int bufIdx = (prevBufIdx < 0) ? 0 : (1 - prevBufIdx); // Ping-pong
    int batchSize = min(num_rays - raysProcessed, s_maxBatchSize);
    cudaStream_t stream = (cudaStream_t)s_streams[bufIdx];

    // --- Copy rays into this slot's pinned host buffer ---
    memcpy(s_h_rays_pinned[bufIdx], rays + raysProcessed,
           batchSize * sizeof(RayBatch));

    // --- Async upload rays to this slot's device buffer ---
    CUDA_CHECK(cudaMemcpyAsync(s_d_rays[bufIdx], s_h_rays_pinned[bufIdx],
                               batchSize * sizeof(RayBatch),
                               cudaMemcpyHostToDevice, stream));

    // --- Set up and upload launch params for this slot ---
    OptixLaunchParams launchParams;
    launchParams.rays = s_d_rays[bufIdx];
    launchParams.results = s_d_results[bufIdx];
    launchParams.num_rays = batchSize;
    launchParams.traversable = s_gas_handle;
    launchParams.triangles = s_d_triangles;

    // Texture shadow data
    launchParams.d_triMaterials = s_d_triMaterials;
    launchParams.d_texShadowTris = s_d_texShadowTris;
    launchParams.d_alphaAtlas = s_d_alphaAtlas;
    launchParams.textureShadowsEnabled = s_textureShadowsEnabled ? 1 : 0;
    launchParams.backfaceWTShadowCull = s_backfaceWTShadowCull ? 1 : 0;
    launchParams.frontfaceWTShadowCull = s_frontfaceWTShadowCull ? 1 : 0;

    CUDA_CHECK(cudaMemcpyAsync(s_d_launchParams[bufIdx], &launchParams,
                               sizeof(OptixLaunchParams),
                               cudaMemcpyHostToDevice, stream));

    // --- Launch trace on this stream (waits for its own uploads) ---
    OPTIX_CHECK(optixLaunch((OptixPipeline)s_pipeline, stream,
                            (CUdeviceptr)s_d_launchParams[bufIdx],
                            sizeof(OptixLaunchParams), &sbt, batchSize, 1, 1));

    // --- Async download results into this slot's pinned host buffer ---
    CUDA_CHECK(cudaMemcpyAsync(
        s_h_results_pinned[bufIdx], s_d_results[bufIdx],
        batchSize * sizeof(RayResult), cudaMemcpyDeviceToHost, stream));

    // --- While this batch traces, collect the *previous* batch's results ---
    if (prevBufIdx >= 0) {
      CUDA_CHECK(cudaStreamSynchronize((cudaStream_t)s_streams[prevBufIdx]));
      memcpy(results + prevRaysProcessed, s_h_results_pinned[prevBufIdx],
             prevBatchSize * sizeof(RayResult));
    }

    prevBufIdx = bufIdx;
    prevBatchSize = batchSize;
    prevRaysProcessed = raysProcessed;
    raysProcessed += batchSize;
  }

  // --- Sync and copy the final batch ---
  if (prevBufIdx >= 0) {
    CUDA_CHECK(cudaStreamSynchronize((cudaStream_t)s_streams[prevBufIdx]));
    memcpy(results + prevRaysProcessed, s_h_results_pinned[prevBufIdx],
           prevBatchSize * sizeof(RayResult));
  }
  return true;
}

//-----------------------------------------------------------------------------
// Visibility matrix slots
//-----------------------------------------------------------------------------
struct VisSlot_t {
  GPUPatchPair *h_pairs;
  unsigned char *h_visible;
  GPUPatchPair *d_pairs;
  unsigned char *d_visible;
  void *d_params;
  cudaStream_t stream;
  cudaEvent_t done;
  // OptiX does not support concurrent launches of one pipeline (optixLaunch in
  // optix_host.h), so each slot has its own.
  OptixPipeline pipeline;
};

static std::vector<VisSlot_t> s_visSlots;
static GPUVisPatch *s_d_visPatches = nullptr;
static int s_visPairsPerSlot = 0;

static void FreeVisSlot(VisSlot_t &slot) {
  if (slot.pipeline)
    optixPipelineDestroy(slot.pipeline);
  if (slot.done)
    cudaEventDestroy(slot.done);
  if (slot.stream)
    cudaStreamDestroy(slot.stream);
  if (slot.d_params)
    cudaFree(slot.d_params);
  if (slot.d_visible)
    cudaFree(slot.d_visible);
  if (slot.d_pairs)
    cudaFree(slot.d_pairs);
  if (slot.h_visible)
    cudaFreeHost(slot.h_visible);
  if (slot.h_pairs)
    cudaFreeHost(slot.h_pairs);
}

int RayTraceOptiX::CreateVisSlots(const GPUVisPatch *patches, int numPatches,
                                  int pairsPerSlot, int maxSlots) {
  FreeVisSlots();
  if (!s_bInitialized || !s_d_sbt_buffer || numPatches <= 0 || maxSlots <= 0)
    return 0;

  // Windows spills VRAM to system memory instead of refusing it, and a spilled
  // scene traces far slower than fewer slots do: stop while some is left.
  const size_t reserve = 256u << 20;
  const size_t patchBytes = (size_t)numPatches * sizeof(GPUVisPatch);
  const size_t pairBytes = (size_t)pairsPerSlot * sizeof(GPUPatchPair);
  auto HasRoom = [&](size_t bytes) {
    size_t freeBytes = 0, totalBytes = 0;
    return cudaMemGetInfo(&freeBytes, &totalBytes) == cudaSuccess &&
           freeBytes >= bytes + reserve;
  };

  if (!HasRoom(patchBytes) ||
      cudaMalloc(&s_d_visPatches, patchBytes) != cudaSuccess) {
    s_d_visPatches = nullptr;
    return 0;
  }
  if (cudaMemcpy(s_d_visPatches, patches, patchBytes, cudaMemcpyHostToDevice) !=
      cudaSuccess) {
    FreeVisSlots();
    return 0;
  }

  s_visPairsPerSlot = pairsPerSlot;
  OptixPipelineCompileOptions pipelineOptions = GetPipelineOptions();
  OptixPipelineLinkOptions linkOptions = {};
  linkOptions.maxTraceDepth = 1;
  OptixProgramGroup programGroups[] = {(OptixProgramGroup)s_visRaygenPG,
                                       (OptixProgramGroup)s_missPG,
                                       (OptixProgramGroup)s_hitgroupPG};

  while ((int)s_visSlots.size() < maxSlots && HasRoom(pairBytes + pairsPerSlot)) {
    VisSlot_t slot = {};

    // the same for every launch of the slot
    OptixLaunchParams params = {};
    params.traversable = s_gas_handle;
    params.triangles = s_d_triangles;
    params.vis_patches = s_d_visPatches;
    params.d_triMaterials = s_d_triMaterials;
    params.d_texShadowTris = s_d_texShadowTris;
    params.d_alphaAtlas = s_d_alphaAtlas;
    params.textureShadowsEnabled = s_textureShadowsEnabled ? 1 : 0;
    params.backfaceWTShadowCull = s_backfaceWTShadowCull ? 1 : 0;
    params.frontfaceWTShadowCull = s_frontfaceWTShadowCull ? 1 : 0;

    bool ok = cudaHostAlloc(&slot.h_pairs, pairBytes, cudaHostAllocDefault) ==
                  cudaSuccess &&
              cudaHostAlloc(&slot.h_visible, pairsPerSlot,
                            cudaHostAllocDefault) == cudaSuccess &&
              cudaMalloc(&slot.d_pairs, pairBytes) == cudaSuccess &&
              cudaMalloc(&slot.d_visible, pairsPerSlot) == cudaSuccess &&
              cudaMalloc(&slot.d_params, sizeof(params)) == cudaSuccess &&
              cudaStreamCreate(&slot.stream) == cudaSuccess &&
              // blocking: the walk needs the core of a thread that waits
              cudaEventCreateWithFlags(&slot.done, cudaEventBlockingSync) ==
                  cudaSuccess &&
              optixPipelineCreate((OptixDeviceContext)s_context,
                                  &pipelineOptions, &linkOptions, programGroups,
                                  3, nullptr, nullptr,
                                  &slot.pipeline) == OPTIX_SUCCESS;
    params.vis_pairs = slot.d_pairs;
    params.vis_visible = slot.d_visible;
    ok = ok && cudaMemcpy(slot.d_params, &params, sizeof(params),
                          cudaMemcpyHostToDevice) == cudaSuccess;
    if (!ok) {
      FreeVisSlot(slot);
      break;
    }
    s_visSlots.push_back(slot);
  }

  const int count = (int)s_visSlots.size();
  if (count == 0)
    FreeVisSlots();
  return count;
}

GPUPatchPair *RayTraceOptiX::VisSlotPairs(int slot) {
  return s_visSlots[slot].h_pairs;
}

// Going on after a failure would leave visibility bytes nobody wrote.
static void VisCudaCheck(cudaError_t err, const char *what) {
  if (err != cudaSuccess)
    Error("Visibility matrix: %s failed: %s\n", what, cudaGetErrorString(err));
}

const unsigned char *RayTraceOptiX::TraceVisSlot(int slotIndex, int numPairs) {
  VisSlot_t &slot = s_visSlots[slotIndex];
  if (numPairs <= 0 || numPairs > s_visPairsPerSlot)
    Error("Visibility matrix: %d pairs in a slot made for %d\n", numPairs,
          s_visPairsPerSlot);

  VisCudaCheck(cudaMemcpyAsync(slot.d_pairs, slot.h_pairs,
                               numPairs * sizeof(GPUPatchPair),
                               cudaMemcpyHostToDevice, slot.stream),
               "the upload");

  OptixShaderBindingTable sbt = {};
  sbt.raygenRecord =
      (CUdeviceptr)s_d_sbt_buffer + 3 * OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordBase =
      (CUdeviceptr)s_d_sbt_buffer + OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordStrideInBytes = OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordCount = 1;
  sbt.hitgroupRecordBase =
      (CUdeviceptr)s_d_sbt_buffer + 2 * OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.hitgroupRecordStrideInBytes = OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.hitgroupRecordCount = 1;

  OptixResult res = optixLaunch(slot.pipeline, slot.stream,
                                (CUdeviceptr)slot.d_params,
                                sizeof(OptixLaunchParams), &sbt, numPairs, 1, 1);
  if (res != OPTIX_SUCCESS)
    Error("Visibility matrix: the launch failed: %s\n", optixGetErrorName(res));

  VisCudaCheck(cudaMemcpyAsync(slot.h_visible, slot.d_visible, numPairs,
                               cudaMemcpyDeviceToHost, slot.stream),
               "the download");
  VisCudaCheck(cudaEventRecord(slot.done, slot.stream), "the event");
  VisCudaCheck(cudaEventSynchronize(slot.done), "the trace");
  // done by now, so this does not wait: it returns an error the stream met
  VisCudaCheck(cudaStreamSynchronize(slot.stream), "the trace");
  return slot.h_visible;
}

void RayTraceOptiX::FreeVisSlots() {
  for (VisSlot_t &slot : s_visSlots)
    FreeVisSlot(slot);
  s_visSlots.clear();
  if (s_d_visPatches)
    cudaFree(s_d_visPatches);
  s_d_visPatches = nullptr;
}

//-----------------------------------------------------------------------------
// TraceDirectLighting — Phase 2 kernel launch
// 1D launch: one thread per lightmap sample
//-----------------------------------------------------------------------------
void RayTraceOptiX::TraceDirectLighting(int numSamples) {
  if (numSamples <= 0)
    return;
  if (!s_bInitialized || !s_d_sbt_buffer)
    GPULightingFailed("TraceDirectLighting", "there is no scene on the GPU");

  AUTO_LOCK(s_Mutex);

  // Build launch params with all Phase 1 device pointers
  OptixLaunchParams params = {};
  params.traversable = s_gas_handle;
  params.triangles = s_d_triangles;

  // Direct lighting data
  params.d_samples = GetDeviceSamples();
  params.d_lights = GetGPULights();
  params.d_clusterLists = GetDeviceClusterLightLists();
  params.d_clusterLightIndices = GetDeviceClusterLightIndices();
  params.d_faceInfos = GetDeviceFaceInfos();
  params.d_lightOutput = GetDeviceDirectLightingOutput();
  params.num_samples = numSamples;
  params.num_lights = GetGPULightCount();

  // num_clusters: we need to pass the cluster count so the kernel can
  // bounds-check. We stored it during upload — query from the data.
  // For now, pass a safe upper bound. The kernel only accesses
  // clusterLists[sample.clusterIndex], so bounds checking uses this.
  // We'll use the count from the uploaded scene data.
  extern int GetGPUClusterCount(); // forward decl
  params.num_clusters = GetGPUClusterCount();

  // Sky light parameters
  params.d_skyDirs = s_d_skyDirs;
  params.numSkyDirs = s_numSkyDirs;
  params.d_skyCameras = s_d_skyCameras;
  params.numSkyCameras = s_numSkyCameras;
  params.sunAngularExtent = s_sunAngularExtent;
  params.numSunSamples =
      (s_sunAngularExtent > 0.0f) ? GPU_SUN_AREA_SAMPLES : 0;
  params.sunShadowSamples = 16;  // Sub-luxel anti-aliasing
  params.sunShadowRadius = 2.0f; // World-space jitter radius

  // Texture shadow data
  params.d_triMaterials = s_d_triMaterials;
  params.d_texShadowTris = s_d_texShadowTris;
  params.d_alphaAtlas = s_d_alphaAtlas;
  params.textureShadowsEnabled = s_textureShadowsEnabled ? 1 : 0;
  params.backfaceWTShadowCull = s_backfaceWTShadowCull ? 1 : 0;
  params.frontfaceWTShadowCull = s_frontfaceWTShadowCull ? 1 : 0;

  // Upload params to device
  CUDA_CHECK_VOID(cudaMemcpy(s_d_launchParams[0], &params,
                             sizeof(OptixLaunchParams),
                             cudaMemcpyHostToDevice));

  // Build SBT pointing to direct lighting raygen (index 4)
  OptixShaderBindingTable sbt = {};
  sbt.raygenRecord =
      (CUdeviceptr)s_d_sbt_buffer + 4 * OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordBase =
      (CUdeviceptr)s_d_sbt_buffer + OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordStrideInBytes = OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.missRecordCount = 1;
  sbt.hitgroupRecordBase =
      (CUdeviceptr)s_d_sbt_buffer + 2 * OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.hitgroupRecordStrideInBytes = OPTIX_SBT_RECORD_HEADER_SIZE;
  sbt.hitgroupRecordCount = 1;

  // Launch: 1D, one thread per sample
  cudaStream_t stream = (cudaStream_t)s_streams[0];
  OPTIX_CHECK_VOID(optixLaunch(
      (OptixPipeline)s_pipeline, stream, (CUdeviceptr)s_d_launchParams[0],
      sizeof(OptixLaunchParams), &sbt, numSamples, 1, 1));

  // Synchronize — results needed immediately
  CUDA_CHECK_VOID(cudaStreamSynchronize(stream));
}

//-----------------------------------------------------------------------------
// UploadSkyDirections — Precompute hemisphere sample directions and upload
// Uses Halton sequence (bases 2, 3) matching CPU's DirectionalSampler_t
//-----------------------------------------------------------------------------
void RayTraceOptiX::UploadSkyDirections(float sunAngularExtent,
                                        int numSkyDirs) {
  if (!s_bInitialized)
    return;

  s_sunAngularExtent = sunAngularExtent;

  // The sky ambient traces as many directions as the CPU's
  // GatherSampleAmbientSkySSE: 162, a quarter under -fast, times the -final /
  // -extrasky scale. A fixed 162 left the GPU's sky ambient sixteen times
  // coarser than the CPU's under -final (#161). A scale that truncates the
  // count to 0 (-extrasky 0.001) runs the CPU's direction loop zero times;
  // its normalisation then divides by a zero hit count and the sky ambient
  // adds nothing to the lightmap. Zero directions here do the same (the
  // kernel skips the sky ambient), where a fallback to 162 lit with a sky
  // the CPU never traced.
  const int NUM_SKY_DIRS = numSkyDirs > 0 ? numSkyDirs : 0;
  // The area sun's jitter reads this buffer too, entries 0..28 for its 29
  // jittered rays: GatherSampleSkyLightSSE draws them from a fresh
  // DirectionalSampler_t, so they are the sampler's first 29 values whatever
  // the sky count. The buffer therefore holds at least that many; with a
  // smaller sky count (-extrasky 0.1: 16) the sun used to repeat directions
  // where the CPU draws 29 distinct ones (#161). The sky loop still reads
  // only its own NUM_SKY_DIRS. (Under -fast the CPU takes 7 sun samples, 6
  // jittered; the GPU's count does not follow it yet: #175.)
  const int NUM_BUFFER_DIRS = NUM_SKY_DIRS > GPU_SUN_AREA_SAMPLES - 1
                                  ? NUM_SKY_DIRS
                                  : GPU_SUN_AREA_SAMPLES - 1;
  std::vector<float3_t> skyDirs(NUM_BUFFER_DIRS);

  // The very sampler the CPU's GatherSampleAmbientSkySSE and sun jitter use,
  // so the two direction sets are the same floats. A copy of its formula
  // started at Halton index 1, but HaltonSequenceGenerator_t::NextValue
  // passes seed++ and GetElement reads the member seed, already incremented:
  // the CPU's first direction is index 2. The copy traced the horizontal
  // index-1 direction instead of index 163, which lit every wall that sees
  // sky along it a few percent brighter than the CPU (#161).
  DirectionalSampler_t sampler;
  for (int j = 0; j < NUM_BUFFER_DIRS; j++) {
    Vector dir = sampler.NextValue();
    skyDirs[j].x = dir.x;
    skyDirs[j].y = dir.y;
    skyDirs[j].z = dir.z;
  }

  // Upload to GPU
  FreeSkyDirections(); // Free any existing buffer
  CUDA_CHECK_VOID(
      cudaMalloc(&s_d_skyDirs, NUM_BUFFER_DIRS * sizeof(float3_t)));
  CUDA_CHECK_VOID(cudaMemcpy(s_d_skyDirs, skyDirs.data(),
                             NUM_BUFFER_DIRS * sizeof(float3_t),
                             cudaMemcpyHostToDevice));
  s_numSkyDirs = NUM_SKY_DIRS;

  Msg("Uploaded %d sky sample directions, %d in the buffer "
      "(sunExtent=%.4f)\n",
      NUM_SKY_DIRS, NUM_BUFFER_DIRS, sunAngularExtent);
}

//-----------------------------------------------------------------------------
// FreeSkyDirections — Free device memory for sky direction buffer
//-----------------------------------------------------------------------------
void RayTraceOptiX::FreeSkyDirections() {
  if (s_d_skyDirs) {
    cudaFree(s_d_skyDirs);
    s_d_skyDirs = nullptr;
  }
  s_numSkyDirs = 0;
}

//-----------------------------------------------------------------------------
// UploadSkyCameras — Upload the map's 3D skybox cameras, so sun and
// sky-ambient rays can be traced inside them the way the CPU's
// TestLine_DoesHitSky does. count == 0 keeps a null buffer: the kernel then
// never recurses.
//-----------------------------------------------------------------------------
void RayTraceOptiX::UploadSkyCameras(const GPUSkyCamera *cams, int count) {
  if (!s_bInitialized)
    return;

  FreeSkyCameras(); // Free any existing buffer
  if (count > 0 && cams) {
    CUDA_CHECK_VOID(cudaMalloc(&s_d_skyCameras, count * sizeof(GPUSkyCamera)));
    CUDA_CHECK_VOID(cudaMemcpy(s_d_skyCameras, cams,
                               count * sizeof(GPUSkyCamera),
                               cudaMemcpyHostToDevice));
    s_numSkyCameras = count;
  }
}

//-----------------------------------------------------------------------------
// FreeSkyCameras — Free device memory for the sky camera buffer
//-----------------------------------------------------------------------------
void RayTraceOptiX::FreeSkyCameras() {
  if (s_d_skyCameras) {
    cudaFree(s_d_skyCameras);
    s_d_skyCameras = nullptr;
  }
  s_numSkyCameras = 0;
}

// CUDA kernel launcher declarations (defined in raytrace_cuda.cu)
extern "C" void LaunchGatherLightKernel(const BounceGatherParams &params,
                                        int block_size);
extern "C" void LaunchGatherLightBumpKernel(const BounceGatherParams &params,
                                            const float3_t *patchBumpNormals,
                                            int block_size);

// -----------------------------------------------------------------------------
// InitBounceBuffers - Allocate bounce buffers and upload static patch data.
// Called once after BuildVisMatrix completes; UploadBounceTransfers fills the
// CSR transfer arrays afterwards.
// -----------------------------------------------------------------------------
long long RayTraceOptiX::BounceBufferBytes(int numPatches,
                                           long long totalTransfers,
                                           bool withBumpNormals) {
  const long long n = numPatches;
  // csrPatch + csrWeight, csrOffsets, needsBumpmap + faceNumber, and 8
  // float3_t per patch: reflectivity, origin, normal, emitlight, addlight,
  // addlightBump (3).
  long long bytes = totalTransfers * (long long)(sizeof(int) + sizeof(float)) +
                    (n + 1) * (long long)sizeof(long long) +
                    n * (long long)(2 * sizeof(int)) +
                    n * (long long)(8 * sizeof(float3_t));
  if (withBumpNormals)
    bytes += n * (long long)(4 * sizeof(float3_t));
  return bytes;
}

// A failed allocation part-way through the upload must not leave the earlier
// buffers holding VRAM, so every step frees all bounce buffers on failure.
#define BOUNCE_CHECK(call)                                                     \
  do {                                                                         \
    cudaError_t err = call;                                                    \
    if (err != cudaSuccess) {                                                  \
      Warning("CUDA Error at %s:%d - %s\n", __FILE__, __LINE__,                \
              cudaGetErrorString(err));                                        \
      FreeBounceBuffers();                                                     \
      return false;                                                            \
    }                                                                          \
  } while (0)

bool RayTraceOptiX::InitBounceBuffers(
    int numPatches, long long totalTransfers, const long long *csrOffsets,
    const float *reflectivity, const float *patchOrigin,
    const float *patchNormal, const int *needsBumpmap, const int *faceNumber,
    const float *bumpNormals, int numBumpPatches) {
  if (!s_bInitialized)
    return false;

  FreeBounceBuffers();

  s_bounceNumPatches = numPatches;
  s_bounceTotalTransfers = totalTransfers;

  Msg("  GPU Bounce: Uploading %d patches, %lld transfers (%.1f MB)...\n",
      numPatches, totalTransfers,
      (double)BounceBufferBytes(numPatches, totalTransfers,
                                bumpNormals && numBumpPatches > 0) /
          (1024.0 * 1024.0));

  // CSR transfer data
  BOUNCE_CHECK(cudaMalloc(&s_d_csrOffsets, (numPatches + 1) * sizeof(long long)));
  BOUNCE_CHECK(cudaMemcpy(s_d_csrOffsets, csrOffsets,
                        (numPatches + 1) * sizeof(long long),
                        cudaMemcpyHostToDevice));

  // Allocated here, filled by UploadBounceTransfers in chunks so the host
  // never holds a second full copy of the transfer lists.
  BOUNCE_CHECK(cudaMalloc(&s_d_csrPatch, (size_t)totalTransfers * sizeof(int)));
  BOUNCE_CHECK(
      cudaMalloc(&s_d_csrWeight, (size_t)totalTransfers * sizeof(float)));

  // Per-patch static data (as float3_t = 3 floats each)
  BOUNCE_CHECK(cudaMalloc(&s_d_reflectivity, numPatches * sizeof(float3_t)));
  BOUNCE_CHECK(cudaMemcpy(s_d_reflectivity, reflectivity,
                        numPatches * sizeof(float3_t), cudaMemcpyHostToDevice));

  BOUNCE_CHECK(cudaMalloc(&s_d_patchOrigin, numPatches * sizeof(float3_t)));
  BOUNCE_CHECK(cudaMemcpy(s_d_patchOrigin, patchOrigin,
                        numPatches * sizeof(float3_t), cudaMemcpyHostToDevice));

  BOUNCE_CHECK(cudaMalloc(&s_d_patchNormal, numPatches * sizeof(float3_t)));
  BOUNCE_CHECK(cudaMemcpy(s_d_patchNormal, patchNormal,
                        numPatches * sizeof(float3_t), cudaMemcpyHostToDevice));

  BOUNCE_CHECK(cudaMalloc(&s_d_needsBumpmap, numPatches * sizeof(int)));
  BOUNCE_CHECK(cudaMemcpy(s_d_needsBumpmap, needsBumpmap,
                        numPatches * sizeof(int), cudaMemcpyHostToDevice));

  BOUNCE_CHECK(cudaMalloc(&s_d_faceNumber, numPatches * sizeof(int)));
  BOUNCE_CHECK(cudaMemcpy(s_d_faceNumber, faceNumber, numPatches * sizeof(int),
                        cudaMemcpyHostToDevice));

  // Per-bounce dynamic buffers (emitlight, addlight)
  BOUNCE_CHECK(cudaMalloc(&s_d_emitlight, numPatches * sizeof(float3_t)));
  BOUNCE_CHECK(cudaMalloc(&s_d_addlight, numPatches * sizeof(float3_t)));
  BOUNCE_CHECK(cudaMalloc(&s_d_addlightBump, numPatches * 3 * sizeof(float3_t)));

  // Bump normals (4 normals per bump-mapped patch, but stored for ALL patches)
  if (bumpNormals && numBumpPatches > 0) {
    BOUNCE_CHECK(cudaMalloc(&s_d_bumpNormals, numPatches * 4 * sizeof(float3_t)));
    BOUNCE_CHECK(cudaMemcpy(s_d_bumpNormals, bumpNormals,
                          numPatches * 4 * sizeof(float3_t),
                          cudaMemcpyHostToDevice));
  }

  s_bounceInitialized = true;
  return true;
}

// Copy transfers [first, first + count) of the CSR into the device arrays.
// Chunks must arrive in order (first == transfers uploaded so far).
// On failure every bounce buffer is freed and GPU bounces are off.
bool RayTraceOptiX::UploadBounceTransfers(long long first, long long count,
                                          const int *csrPatch,
                                          const float *csrWeight) {
  if (!s_bounceInitialized || first != s_bounceTransfersUploaded ||
      count < 0 || first + count > s_bounceTotalTransfers) {
    Warning("GPU Bounce: transfer chunk [%lld, +%lld) outside %lld\n", first,
            count, s_bounceTotalTransfers);
    FreeBounceBuffers();
    return false;
  }
  BOUNCE_CHECK(cudaMemcpy(s_d_csrPatch + first, csrPatch,
                          (size_t)count * sizeof(int), cudaMemcpyHostToDevice));
  BOUNCE_CHECK(cudaMemcpy(s_d_csrWeight + first, csrWeight,
                          (size_t)count * sizeof(float),
                          cudaMemcpyHostToDevice));
  s_bounceTransfersUploaded += count;
  return true;
}

#undef BOUNCE_CHECK

// -----------------------------------------------------------------------------
// GatherLightGPU - Run one bounce iteration on GPU
// Uploads emitlight, launches kernels, downloads addlight
// Instrumented with CUDA events for sub-phase profiling
// -----------------------------------------------------------------------------
void RayTraceOptiX::GatherLightGPU(const float *emitlight, float *addlight,
                                   float *addlightBump) {
  if (!s_bounceInitialized ||
      s_bounceTransfersUploaded != s_bounceTotalTransfers) {
    Error("GPU Bounce: gather called with %lld of %lld transfers uploaded\n",
          s_bounceTransfersUploaded, s_bounceTotalTransfers);
  }

  int numPatches = s_bounceNumPatches;

  // Create CUDA events for timing
  cudaEvent_t evStart, evAfterUpload, evAfterKernel, evEnd;
  cudaEventCreate(&evStart);
  cudaEventCreate(&evAfterUpload);
  cudaEventCreate(&evAfterKernel);
  cudaEventCreate(&evEnd);

  // --- Upload phase ---
  cudaEventRecord(evStart);

  CUDA_CHECK_VOID(cudaMemcpy(s_d_emitlight, emitlight,
                             numPatches * sizeof(float3_t),
                             cudaMemcpyHostToDevice));
  CUDA_CHECK_VOID(cudaMemset(s_d_addlight, 0, numPatches * sizeof(float3_t)));
  CUDA_CHECK_VOID(
      cudaMemset(s_d_addlightBump, 0, numPatches * 3 * sizeof(float3_t)));

  cudaEventRecord(evAfterUpload);

  // --- Kernel phase ---
  BounceGatherParams params;
  params.csrOffsets = s_d_csrOffsets;
  params.csrPatch = s_d_csrPatch;
  params.csrWeight = s_d_csrWeight;
  params.emitlight = s_d_emitlight;
  params.reflectivity = s_d_reflectivity;
  params.patchOrigin = s_d_patchOrigin;
  params.patchNormal = s_d_patchNormal;
  params.addlight = s_d_addlight;
  params.needsBumpmap = s_d_needsBumpmap;
  params.faceNumber = s_d_faceNumber;
  params.addlightBump = s_d_addlightBump;
  params.numPatches = numPatches;
  params.patchOffset = 0; // All patches in one batch, no offset needed

  const int blockSize = 256;

  // A kernel launch returns nothing: its error is read back below. Clear what
  // an earlier call left there, which its own caller has dealt with.
  cudaGetLastError();
  LaunchGatherLightKernel(params, blockSize);

  if (s_d_bumpNormals) {
    LaunchGatherLightBumpKernel(params, s_d_bumpNormals, blockSize);
  }
  CUDA_CHECK_VOID(cudaGetLastError());

  cudaEventRecord(evAfterKernel);

  // --- Download phase ---
  CUDA_CHECK_VOID(cudaDeviceSynchronize());

  CUDA_CHECK_VOID(cudaMemcpy(addlight, s_d_addlight,
                             numPatches * sizeof(float3_t),
                             cudaMemcpyDeviceToHost));

  if (addlightBump) {
    CUDA_CHECK_VOID(cudaMemcpy(addlightBump, s_d_addlightBump,
                               numPatches * 3 * sizeof(float3_t),
                               cudaMemcpyDeviceToHost));
  }

  cudaEventRecord(evEnd);
  cudaEventSynchronize(evEnd);

  // Accumulate timing
  float uploadMs = 0, kernelMs = 0, downloadMs = 0;
  cudaEventElapsedTime(&uploadMs, evStart, evAfterUpload);
  cudaEventElapsedTime(&kernelMs, evAfterUpload, evAfterKernel);
  cudaEventElapsedTime(&downloadMs, evAfterKernel, evEnd);

  s_bounceUploadMs += uploadMs;
  s_bounceKernelMs += kernelMs;
  s_bounceDownloadMs += downloadMs;
  s_bounceProfileCount++;

  cudaEventDestroy(evStart);
  cudaEventDestroy(evAfterUpload);
  cudaEventDestroy(evAfterKernel);
  cudaEventDestroy(evEnd);
}

// -----------------------------------------------------------------------------
// FreeBounceBuffers - Release all GPU bounce memory
// -----------------------------------------------------------------------------
void RayTraceOptiX::FreeBounceBuffers() {
  if (s_d_csrOffsets) {
    cudaFree(s_d_csrOffsets);
    s_d_csrOffsets = nullptr;
  }
  if (s_d_csrPatch) {
    cudaFree(s_d_csrPatch);
    s_d_csrPatch = nullptr;
  }
  if (s_d_csrWeight) {
    cudaFree(s_d_csrWeight);
    s_d_csrWeight = nullptr;
  }
  if (s_d_reflectivity) {
    cudaFree(s_d_reflectivity);
    s_d_reflectivity = nullptr;
  }
  if (s_d_patchOrigin) {
    cudaFree(s_d_patchOrigin);
    s_d_patchOrigin = nullptr;
  }
  if (s_d_patchNormal) {
    cudaFree(s_d_patchNormal);
    s_d_patchNormal = nullptr;
  }
  if (s_d_needsBumpmap) {
    cudaFree(s_d_needsBumpmap);
    s_d_needsBumpmap = nullptr;
  }
  if (s_d_faceNumber) {
    cudaFree(s_d_faceNumber);
    s_d_faceNumber = nullptr;
  }
  if (s_d_emitlight) {
    cudaFree(s_d_emitlight);
    s_d_emitlight = nullptr;
  }
  if (s_d_addlight) {
    cudaFree(s_d_addlight);
    s_d_addlight = nullptr;
  }
  if (s_d_addlightBump) {
    cudaFree(s_d_addlightBump);
    s_d_addlightBump = nullptr;
  }
  if (s_d_bumpNormals) {
    cudaFree(s_d_bumpNormals);
    s_d_bumpNormals = nullptr;
  }
  s_bounceNumPatches = 0;
  s_bounceTotalTransfers = 0;
  s_bounceTransfersUploaded = 0;
  s_bounceInitialized = false;
}

// -----------------------------------------------------------------------------
// PrintBounceProfile - Print accumulated GPU bounce sub-phase timing
// -----------------------------------------------------------------------------
void RayTraceOptiX::PrintBounceProfile() {
  if (s_bounceProfileCount == 0)
    return;

  float totalMs = s_bounceUploadMs + s_bounceKernelMs + s_bounceDownloadMs;
  Msg("\nGPU Bounce Profile (%d bounces, %.1f ms total):\n",
      s_bounceProfileCount, totalMs);
  Msg("  Upload (H->D):  %6.1f ms  (%4.1f%%)\n", s_bounceUploadMs,
      totalMs > 0 ? 100.0f * s_bounceUploadMs / totalMs : 0);
  Msg("  Kernels (GPU):  %6.1f ms  (%4.1f%%)\n", s_bounceKernelMs,
      totalMs > 0 ? 100.0f * s_bounceKernelMs / totalMs : 0);
  Msg("  Download (D->H):%6.1f ms  (%4.1f%%)\n", s_bounceDownloadMs,
      totalMs > 0 ? 100.0f * s_bounceDownloadMs / totalMs : 0);
  Msg("  Avg per bounce: %6.2f ms\n", totalMs / s_bounceProfileCount);
}

// -----------------------------------------------------------------------------
// ResetBounceProfile - Reset accumulated GPU bounce profiling data
// -----------------------------------------------------------------------------
void RayTraceOptiX::ResetBounceProfile() {
  s_bounceUploadMs = 0.0f;
  s_bounceKernelMs = 0.0f;
  s_bounceDownloadMs = 0.0f;
  s_bounceProfileCount = 0;
}

// -----------------------------------------------------------------------------
// UploadTextureShadowData - Upload per-triangle material data and alpha
// texture atlas to GPU for texture shadow support in any-hit shader
// -----------------------------------------------------------------------------
void RayTraceOptiX::UploadTextureShadowData(
    const int *triangleMaterials, int numTriangles,
    const GPUTextureShadowTri *materialEntries, int numMaterialEntries,
    const unsigned char *alphaAtlas, int atlasSize) {
  if (!s_bInitialized)
    return;

  // Free any previous data
  FreeTextureShadowData();

  if (numMaterialEntries == 0 || atlasSize == 0) {
    Msg("No texture shadow data to upload (0 material entries).\n");
    s_textureShadowsEnabled = false;
    return;
  }

  // Upload per-triangle material indices
  size_t triMatSize = (size_t)numTriangles * sizeof(int);
  CUDA_CHECK_VOID(cudaMalloc((void **)&s_d_triMaterials, triMatSize));
  CUDA_CHECK_VOID(cudaMemcpy(s_d_triMaterials, triangleMaterials, triMatSize,
                             cudaMemcpyHostToDevice));

  // Upload per-material-entry UV + atlas data
  size_t matEntrySize =
      (size_t)numMaterialEntries * sizeof(GPUTextureShadowTri);
  CUDA_CHECK_VOID(cudaMalloc((void **)&s_d_texShadowTris, matEntrySize));
  CUDA_CHECK_VOID(cudaMemcpy(s_d_texShadowTris, materialEntries, matEntrySize,
                             cudaMemcpyHostToDevice));

  // Upload flattened alpha texture atlas
  CUDA_CHECK_VOID(cudaMalloc((void **)&s_d_alphaAtlas, atlasSize));
  CUDA_CHECK_VOID(cudaMemcpy(s_d_alphaAtlas, alphaAtlas, atlasSize,
                             cudaMemcpyHostToDevice));

  s_textureShadowsEnabled = true;

  Msg("Uploaded Texture Shadow Data: %d material entries, %d triangles, "
      "%.2f MB alpha atlas\n",
      numMaterialEntries, numTriangles, atlasSize / (1024.0f * 1024.0f));
}

// -----------------------------------------------------------------------------
// FreeTextureShadowData - Release GPU texture shadow buffers
// -----------------------------------------------------------------------------
void RayTraceOptiX::FreeTextureShadowData() {
  if (s_d_triMaterials) {
    cudaFree(s_d_triMaterials);
    s_d_triMaterials = nullptr;
  }
  if (s_d_texShadowTris) {
    cudaFree(s_d_texShadowTris);
    s_d_texShadowTris = nullptr;
  }
  if (s_d_alphaAtlas) {
    cudaFree(s_d_alphaAtlas);
    s_d_alphaAtlas = nullptr;
  }
  s_textureShadowsEnabled = false;
}
