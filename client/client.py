"""Standalone CLI using the same navigation transport as the web server."""
if __package__:
    from . import bxi_client
else:
    import bxi_client

ApiError = bxi_client.ApiError
decode_cloud = bxi_client.decode_cloud
decode_grid = bxi_client.decode_grid


class NavigationClient(bxi_client.NavigationClient):
    client_id = "bxi-navigation-client"


def main():
    bxi_client.main(NavigationClient)


if __name__ == "__main__":
    main()
