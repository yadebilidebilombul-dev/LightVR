#include <iostream>
#include <vector>
#include <string>
#include <cstdint>

// Simple base64 test
static const char* BASE64_CHARS = 
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::string Base64Encode(const uint8_t* data, size_t len) {
    std::string result;
    result.reserve((len + 2) / 3 * 4);
    
    int val = 0;
    int valb = -6;
    for (size_t i = 0; i < len; ++i) {
        val = (val << 8) + data[i];
        valb += 8;
        while (valb >= 0) {
            result.push_back(BASE64_CHARS[(val >> valb) & 0x3F]);
            valb -= 6;
        }
    }
    if (valb > -6) result.push_back(BASE64_CHARS[((val << 8) >> (valb + 8)) & 0x3F]);
    return result;
}

int main() {
    // Create simple test image
    int width = 320;
    int height = 240;
    
    // Create BGR image buffer
    std::vector<uint8_t> image(width * height * 3, 0);
    
    // Set some pixels to test
    for (int i = 0; i < 100; i++) {
        image[i * 3] = 255;      // Blue channel
        image[i * 3 + 1] = 0;    // Green channel
        image[i * 3 + 2] = 0;    // Red channel
    }
    
    // Create BMP header
    int image_data_size = width * height * 3;
    int bmp_size = 54 + image_data_size;
    
    std::vector<uint8_t> bmp_data(bmp_size);
    
    // BMP File Header (14 bytes)
    uint8_t* p = bmp_data.data();
    p[0] = 'B';
    p[1] = 'M';
    *(uint32_t*)(p + 2) = bmp_size;  // File size
    *(uint32_t*)(p + 6) = 0;          // Reserved
    *(uint32_t*)(p + 10) = 54;        // Offset to pixel data
    
    // BMP Info Header (40 bytes)
    *(uint32_t*)(p + 14) = 40;        // DIB header size
    *(int32_t*)(p + 18) = width;      // Width
    *(int32_t*)(p + 22) = height;     // Height
    *(uint16_t*)(p + 26) = 1;         // Planes
    *(uint16_t*)(p + 28) = 24;        // Bits per pixel
    *(uint32_t*)(p + 30) = 0;         // Compression
    *(uint32_t*)(p + 34) = image_data_size;
    
    // Copy image data
    std::memcpy(p + 54, image.data(), image_data_size);
    
    // Encode to base64
    std::string base64 = Base64Encode(bmp_data.data(), bmp_data.size());
    
    std::cout << "Base64 encoded BMP: " << base64.substr(0, 100) << "..." << std::endl;
    std::cout << "Total size: " << base64.size() << " bytes" << std::endl;
    
    return 0;
}
