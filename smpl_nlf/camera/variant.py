"""Generate a dimension-matched Insta360 streamer from the shared source."""

def replace_once(source, old, new):
    if source.count(old) != 1:
        raise RuntimeError(f'Expected one occurrence of {old!r}, got {source.count(old)}')
    return source.replace(old, new)


def variant(source, width, height, bitrate):
    assert width == 2 * height
    mode = f'RES_{width}_{height}P30'
    changes = [
        ('constexpr int kWidth = 3840, kHeight = 1920;', f'constexpr int kWidth = {width}, kHeight = {height};'),
        ('int crop = 1920;', f'int crop = {height};'),
        ('o.crop > 1920', f'o.crop > {height}'),
        ('"width=3840", "height=1920"', f'"width={width}", "height={height}"'),
        ('const int crop_start = (1920 - options.crop) / 2;', f'const int crop_start = ({height} - options.crop) / 2;'),
        ('u >= 1920 || v >= 1920', f'u >= {height} || v >= {height}'),
        ('1920.0f + 1919.0f - v', f'{float(height):.1f}f + {float(height - 1):.1f}f - v'),
        ('1919.0f - u', f'{float(height - 1):.1f}f - u'),
        ('cv::Rect(1920, 0, 1920, 1920)', f'cv::Rect({height}, 0, {height}, {height})'),
        ('RES_3840_1920P30;', f'{mode};'),
        ('expected 3840x1920 BGR dual-fisheye input', f'expected {width}x{height} BGR dual-fisheye input'),
        ('ONE X2 rejected 3840x1920 at 30 fps live mode', f'ONE X2 rejected {width}x{height} at 30 fps live mode'),
        ('ONE X2 streaming; decoding 3840x1920 dual fisheye to ERP', f'ONE X2 streaming; decoding {width}x{height} dual fisheye to ERP'),
        ('param.video_bitrate = 20 * 1024 * 1024;', f'param.video_bitrate = {bitrate} * 1024 * 1024;'),
    ]
    for old, new in changes:
        if old != new:
            source = replace_once(source, old, new)
    return source



if __name__ == '__main__':
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--profile', nargs=3, type=int)
    args = parser.parse_args()
    source = args.source.read_text()
    if args.profile:
        source = variant(source, *args.profile)
    source = replace_once(source, 'cv::setNumThreads(2);', 'cv::setNumThreads(4);')
    args.output.write_text(source)
