// The one translation unit that holds the implementation of the stb single-header libraries the project uses.
// Compiled as part of the third-party target `stb` (no warnings); project code only includes the headers.

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#include "stb_image.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO
#include "stb_image_write.h"
