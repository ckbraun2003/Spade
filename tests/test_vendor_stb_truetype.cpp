// ---------------------------------------------------------------------------
// test_vendor_stb_truetype.cpp -- the vendored stb_truetype.h (vendor/stb_truetype/, H2 step 1) is the file the README pins: the bytes hash to the pinned sha256, the size and the first line are
// the pinned ones, the two-licence block is whole, no byte of it was rewritten (no CR), and the README names the same commit, digest, version and the fonts rule. A changed header fails here
// until its README and these constants change with it, in one change.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "world/sha256.hpp"

namespace {

constexpr const char* kPinnedCommit = "9f755b604db3492df2cbeb39bf84b81e3e3932e3";
constexpr const char* kPinnedSha256 = "428cfe93520f2aed5e413a220b0db5bba5b17e2ebe5a64e4a8efa9eeeb67ec5f";
constexpr std::size_t kPinnedBytes = 209182;

[[nodiscard]] std::string read_vendor_file(const char* name) {
    const std::filesystem::path path = std::filesystem::path(SPADE_REPO_DIR) / "vendor" / "stb_truetype" / name;
    std::ifstream in(path, std::ios::binary);
    EXPECT_TRUE(in.good()) << path.string();
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

}  // namespace

TEST(VendorStbTruetype, TheCommittedHeaderIsTheBytesTheReadmePins) {
    const std::string header = read_vendor_file("stb_truetype.h");
    ASSERT_FALSE(header.empty());
    EXPECT_EQ(header.size(), kPinnedBytes);
    EXPECT_EQ(spade::sha256_hex(header), kPinnedSha256) << "the vendored header changed: re-pin it (README and these constants together), on the owner's word";
    EXPECT_EQ(header.find('\r'), std::string::npos) << "a CR means a checkout rewrote its line endings (.gitattributes marks the file -text)";
}

TEST(VendorStbTruetype, TheHeaderNamesItsVersionAndKeepsBothLicencesWhole) {
    const std::string header = read_vendor_file("stb_truetype.h");
    EXPECT_EQ(header.rfind("// stb_truetype.h - v1.28 - public domain\n", 0), 0u) << "the first line is the pinned version";
    const std::size_t licences = header.find("This software is available under 2 licenses -- choose whichever you prefer.");
    ASSERT_NE(licences, std::string::npos);
    const std::size_t mit = header.find("ALTERNATIVE A - MIT License", licences);
    const std::size_t unlicense = header.find("ALTERNATIVE B - Public Domain (www.unlicense.org)", licences);
    ASSERT_NE(mit, std::string::npos);
    ASSERT_NE(unlicense, std::string::npos);
    EXPECT_LT(mit, unlicense);
    EXPECT_NE(header.find("THE SOFTWARE IS PROVIDED \"AS IS\"", mit), std::string::npos) << "the MIT warranty text";
    EXPECT_NE(header.find("This is free and unencumbered software released into the public domain.", unlicense), std::string::npos) << "the unlicense text";
}

TEST(VendorStbTruetype, TheReadmeNamesTheSameCommitDigestVersionAndTheFontsRule) {
    const std::string readme = read_vendor_file("README.md");
    ASSERT_FALSE(readme.empty());
    EXPECT_NE(readme.find(kPinnedCommit), std::string::npos) << "the pinned commit";
    EXPECT_NE(readme.find(kPinnedSha256), std::string::npos) << "the pinned digest";
    EXPECT_NE(readme.find(std::to_string(kPinnedBytes) + " bytes"), std::string::npos);
    EXPECT_NE(readme.find("v1.28"), std::string::npos);
    EXPECT_NE(readme.find(std::string("https://raw.githubusercontent.com/nothings/stb/") + kPinnedCommit + "/stb_truetype.h"), std::string::npos) << "the exact URL it came from";
    EXPECT_NE(readme.find("sha256sum"), std::string::npos) << "the two tools that checked it";
    EXPECT_NE(readme.find("Get-FileHash"), std::string::npos);
    EXPECT_NE(readme.find("MIT"), std::string::npos) << "the licence";
    EXPECT_NE(readme.find("Public domain"), std::string::npos);
    EXPECT_NE(readme.find("host-supplied, trusted files only"), std::string::npos) << "the fonts rule";
    EXPECT_NE(readme.find("No font is ever fetched"), std::string::npos);
}
