/* Maps flash through ESP-IDF's own table although the flash driver is the one in ROM (CONFIG_SPI_FLASH_ROM_IMPL).
 *
 * With that option ESP-IDF 6.2 also takes spi_flash_mmap() from ROM, which keeps a table of its own and knows nothing of PSRAM. At boot it maps
 * the partition table into a page past the 128th, in the middle of the PSRAM, and leaves the page invalid. The first recording
 * that got there (7.7 MB in) then ended in abort(). */
#include "sdkconfig.h"
#if CONFIG_SPI_FLASH_ROM_IMPL
#include "esp_mmu_map.h"
#include "spi_flash_mmap.h"

esp_err_t __wrap_spi_flash_mmap(size_t from, size_t size, spi_flash_mmap_flag_t flags, const void **out, spi_flash_mmap_handle_t *handle);
void __wrap_spi_flash_munmap(spi_flash_mmap_handle_t handle);

esp_err_t __wrap_spi_flash_mmap(size_t from, size_t size, spi_flash_mmap_flag_t flags, const void **out, spi_flash_mmap_handle_t *handle) {
    const mmu_mem_caps_t caps = flags & SPI_FLASH_MMAP_FLAG_INST ? MMU_MEM_CAP_EXEC | MMU_MEM_CAP_32BIT : MMU_MEM_CAP_READ | MMU_MEM_CAP_8BIT;
    void *at = NULL;
    const esp_err_t e = esp_mmu_map(from, size, MMU_TARGET_FLASH0, caps, ESP_MMU_MMAP_FLAG_PADDR_SHARED, &at);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return e;
    *out = at;
    *handle = e == ESP_OK ? (spi_flash_mmap_handle_t)at : 0; /* mapped before, by someone else: nothing to undo */
    return ESP_OK;
}

void __wrap_spi_flash_munmap(spi_flash_mmap_handle_t handle) {
    if (handle) (void)esp_mmu_unmap((void *)handle);
}
#endif
