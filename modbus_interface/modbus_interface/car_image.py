from PIL import Image, ImageDraw

# Create a blank image
width, height = 30, 50  # size of robot
img = Image.new('RGBA', (width, height), (0, 0, 0, 0))  # transparent background

draw = ImageDraw.Draw(img)
draw.rectangle([0, 0, width, height], fill=(255, 0, 0, 255))  # red body
draw.rectangle([10, 0, 20, 10], fill=(0, 0, 0, 255))  # black top to mark "front"

# Save the image in the same folder
img.save("car.png")
print("✅ Dummy car.png created in current folder!")
