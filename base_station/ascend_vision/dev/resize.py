import os
from PIL import Image

def batch_resize_images(input_folder, output_folder):
    # Create output folder if it doesn't exist
    if not os.path.exists(output_folder):
        os.makedirs(output_folder)
        
    # Supported image extensions
    valid_extensions = ('.jpg', '.jpeg', '.png', '.bmp', '.webp')
    
    for filename in os.listdir(input_folder):
        if filename.lower().endswith(valid_extensions):
            input_path = os.path.join(input_folder, filename)
            output_path = os.path.join(output_folder, filename)
            
            try:
                with Image.open(input_path) as img:
                    # Convert to RGB if saving a PNG with alpha channel to JPEG
                    if img.mode in ("RGBA", "P"):
                        img = img.convert("RGB")
                        
                    resized_img = img.resize((64, 64), Image.ANTIALIAS)
                    resized_img.save(output_path)
                    print(f"Resized: {filename}")
            except Exception as e:
                print(f"Failed to process {filename}: {e}")

# Example usage
batch_resize_images("references_64", "references")

